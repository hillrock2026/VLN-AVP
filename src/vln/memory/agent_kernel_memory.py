"""Thin Python client for the Agent-Kernel Memory integration host.

This module does not implement Memory. It computes deterministic
Memory identities for a ParkingExperience, invokes the compiled
``memory_host`` process (which owns the real Agent-Kernel Memory and
SQLite provider), and maps the response back to Python values.

Retain and retrieve deliberately run in separate processes: the
database, not Python memory, must carry the experience across.
"""

from __future__ import annotations

import json
import os
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional, Union

from vln.observability.trace import span

from .parking_experience import (
    EXPERIENCE_DOMAIN_NAME,
    EXPERIENCE_SCHEMA,
    EXPERIENCE_SCHEMA_VERSION,
    ParkingExperience,
)
from .unified_episode import (
    EPISODE_DOMAIN_NAME,
    EPISODE_SCHEMA,
    EPISODE_SCHEMA_VERSION as EPISODE_SCHEMA_VERSION_,
    UnifiedEpisode,
)

__all__ = [
    "AgentKernelMemoryClient",
    "ExperienceMemoryIds",
    "MemoryHostError",
    "MemoryHostUnavailable",
    "MemoryObjectNotFound",
    "MemoryWriteResult",
    "StoredEpisode",
    "StoredExperience",
    "StoredExperienceDescriptor",
    "StoredExperienceIndex",
    "default_memory_db_path",
    "episode_memory_ids",
    "experience_memory_ids",
    "experience_memory_metadata",
]

_EPOCH_US = 0
_MAX_IDENTITY = (1 << 63) - 1


class MemoryHostError(RuntimeError):
    """The memory host rejected a request or failed."""


class MemoryHostUnavailable(MemoryHostError):
    """The memory host executable is not available."""


class MemoryObjectNotFound(MemoryHostError):
    """The requested experience object does not exist."""


@dataclass(frozen=True)
class ExperienceMemoryIds:
    domain_id: int
    entry_id: int
    object_id: int


@dataclass(frozen=True)
class MemoryWriteResult:
    status: str
    already_present: bool
    entry_id: int
    object_id: int
    domain_id: int
    pid: int
    metadata: Mapping[str, Any]
    raw: Mapping[str, Any]


@dataclass(frozen=True)
class StoredExperience:
    experience: ParkingExperience
    content: str
    metadata: Mapping[str, Any]
    entry_metadata: Mapping[str, Any]
    entry_id: int
    object_id: int
    domain_id: int
    pid: int
    raw: Mapping[str, Any]


@dataclass(frozen=True)
class StoredExperienceDescriptor:
    experience_id: str
    entry_id: int
    domain_id: int
    object_id: int
    metadata: Mapping[str, Any]


@dataclass(frozen=True)
class StoredEpisode:
    """A unified episode recovered from the Agent-Kernel Memory host."""

    episode: UnifiedEpisode
    content: str
    metadata: Mapping[str, Any]
    entry_metadata: Mapping[str, Any]
    entry_id: int
    object_id: int
    domain_id: int
    pid: int
    raw: Mapping[str, Any]


@dataclass(frozen=True)
class StoredExperienceIndex:
    descriptors: tuple[StoredExperienceDescriptor, ...]
    skipped_count: int
    ignored: tuple[Mapping[str, Any], ...]
    raw: Mapping[str, Any]


def _fnv1a64(text: str) -> int:
    value = 1469598103934665603
    for byte in text.encode("utf-8"):
        value ^= byte
        value = (value * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return value & _MAX_IDENTITY


def _identity(text: str, *, fallback: int) -> int:
    value = _fnv1a64(text)
    return value if value != 0 else fallback


def experience_memory_ids(experience_id: str) -> ExperienceMemoryIds:
    """Stable Agent-Kernel identities for one experience.

    The same experience always maps to the same Domain/Entry/Object
    identities, which makes re-ingestion idempotent and lets a later
    process name the exact Entry it wants to recover.
    """

    if not isinstance(experience_id, str) or not experience_id.strip():
        raise ValueError("experience_id must be a non-blank string")
    domain_id = _identity(
        f"domain:{EXPERIENCE_DOMAIN_NAME}", fallback=1
    )
    object_id = _identity(f"object:{experience_id}", fallback=2)
    entry_id = _identity(f"entry:{experience_id}", fallback=3)
    if entry_id == object_id:
        entry_id = _identity(f"entry2:{experience_id}", fallback=4)
    if entry_id == object_id or entry_id == domain_id or object_id == domain_id:
        raise MemoryHostError("deterministic memory identity collision")
    return ExperienceMemoryIds(
        domain_id=domain_id, entry_id=entry_id, object_id=object_id
    )


def experience_memory_metadata(experience: ParkingExperience) -> dict[str, Any]:
    return experience.to_memory_metadata()


def episode_memory_ids(episode_id: str) -> ExperienceMemoryIds:
    """Stable Agent-Kernel identities for one unified episode.

    Same deterministic scheme as :func:`experience_memory_ids`, under the
    distinct episode domain, so episodes and legacy experiences never
    collide and re-ingesting a run is idempotent.
    """

    if not isinstance(episode_id, str) or not episode_id.strip():
        raise ValueError("episode_id must be a non-blank string")
    domain_id = _identity(
        f"domain:{EPISODE_DOMAIN_NAME}", fallback=11
    )
    object_id = _identity(f"object:{episode_id}", fallback=12)
    entry_id = _identity(f"entry:{episode_id}", fallback=13)
    if entry_id == object_id:
        entry_id = _identity(f"entry2:{episode_id}", fallback=14)
    if entry_id == object_id or entry_id == domain_id or object_id == domain_id:
        raise MemoryHostError("deterministic memory identity collision")
    return ExperienceMemoryIds(
        domain_id=domain_id, entry_id=entry_id, object_id=object_id
    )


def _episode_domain_metadata() -> dict[str, Any]:
    return {
        "core": {
            "name": EPISODE_DOMAIN_NAME,
            "label": EPISODE_DOMAIN_NAME,
            "description": "VLN-AVP unified parking episode domain",
            "tags": ["vln", "parking", "episode"],
            "creation_time_us": _EPOCH_US,
        },
        "version": EPISODE_SCHEMA_VERSION_,
        "classification": EPISODE_SCHEMA,
        "retention_policy": "parking-episode-v1",
        "annotations": [],
    }


def _domain_metadata() -> dict[str, Any]:
    return {
        "core": {
            "name": EXPERIENCE_DOMAIN_NAME,
            "label": EXPERIENCE_DOMAIN_NAME,
            "description": "VLN-AVP verified parking experience domain",
            "tags": ["vln", "parking", "experience"],
            "creation_time_us": _EPOCH_US,
        },
        "version": EXPERIENCE_SCHEMA_VERSION,
        "classification": EXPERIENCE_SCHEMA,
        "retention_policy": "parking-experience-v1",
        "annotations": [],
    }


def default_memory_db_path() -> Path:
    """Configured default database path; never created on import.

    ``VLN_MEMORY_DB`` wins. Otherwise the project data directory
    (``data/memory``, already git-ignored) under the current working
    directory is used. Tests always pass an explicit temporary path.
    """

    configured = os.environ.get("VLN_MEMORY_DB")
    if configured is not None and configured.strip():
        return Path(configured).expanduser()
    return Path.cwd() / "data" / "memory" / "vln_avp_memory.sqlite3"


class AgentKernelMemoryClient:
    """Run one Agent-Kernel Memory operation per host process."""

    def __init__(
        self,
        db_path: Optional[Union[str, Path]] = None,
        *,
        executable: Optional[Union[str, Path]] = None,
        timeout_s: float = 30.0,
    ) -> None:
        self.db_path = (
            Path(db_path).expanduser()
            if db_path is not None
            else default_memory_db_path()
        )
        configured = executable
        if configured is None:
            configured = os.environ.get("VLN_MEMORY_HOST_EXE")
        self.executable = (
            Path(configured).expanduser() if configured else None
        )
        self.timeout_s = float(timeout_s)

    @property
    def available(self) -> bool:
        return (
            self.executable is not None
            and self.executable.is_file()
            and os.access(self.executable, os.X_OK)
        )

    def _require_host(self) -> Path:
        if self.executable is None:
            raise MemoryHostUnavailable(
                "memory host executable is not configured; set "
                "VLN_MEMORY_HOST_EXE or pass executable="
            )
        if not self.available:
            raise MemoryHostUnavailable(
                f"memory host executable is not runnable: {self.executable}"
            )
        return self.executable

    def _run(self, request: Mapping[str, Any]) -> Mapping[str, Any]:
        executable = self._require_host()
        payload = json.dumps(request, ensure_ascii=False, separators=(",", ":"))
        command = request.get("command")
        started = time.perf_counter()
        with span(
            "memory.host_call",
            metadata={
                "command": command,
                "db_path": str(self.db_path),
                "timeout_s": self.timeout_s,
                "request_bytes": len(payload),
            },
        ) as item:
            try:
                completed = subprocess.run(
                    [str(executable)],
                    input=payload,
                    text=True,
                    capture_output=True,
                    timeout=self.timeout_s,
                    check=False,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                item.set(
                    error=f"{type(exc).__name__}: {exc}",
                    elapsed_ms=round((time.perf_counter() - started) * 1000.0, 3),
                )
                item.set_status("error")
                raise MemoryHostError(f"memory host invocation failed: {exc}") from exc
            item.set(
                elapsed_ms=round((time.perf_counter() - started) * 1000.0, 3),
                returncode=completed.returncode,
                response_bytes=len(completed.stdout or ""),
                stderr_bytes=len(completed.stderr or ""),
            )
        stdout = completed.stdout.strip()
        if not stdout:
            detail = completed.stderr.strip()
            raise MemoryHostError(
                f"memory host produced no response (rc={completed.returncode})"
                + (f": {detail}" if detail else "")
            )
        try:
            response = json.loads(stdout)
        except ValueError as exc:
            raise MemoryHostError(
                f"memory host response is not JSON: {stdout[:200]!r}"
            ) from exc
        if not isinstance(response, Mapping):
            raise MemoryHostError("memory host response is not an object")
        if response.get("ok") is True:
            return response
        error = response.get("error")
        error = error if isinstance(error, Mapping) else {}
        error_type = error.get("type")
        message = error.get("message") or response.get("status") or "memory failure"
        if error_type == "MemoryNotFound":
            raise MemoryObjectNotFound(str(message))
        raise MemoryHostError(f"{error_type or 'MemoryHostError'}: {message}")

    def check(self) -> Mapping[str, Any]:
        return self._run(
            {"command": "check", "db_path": str(self.db_path)}
        )

    def list_stored_experiences(self) -> StoredExperienceIndex:
        """Enumerate persisted experience identities without reading content.

        The provider list is only an index. Callers must recover each
        candidate through ``retrieve_experience`` (MemoryService
        RestoreEntry + Retrieve) before using it. A missing database or
        empty store yields an empty index, not an error and not a new
        database file.
        """

        if not self.db_path.is_file():
            return StoredExperienceIndex(
                descriptors=(),
                skipped_count=0,
                ignored=(),
                raw={"ok": True, "status": "database_missing"},
            )
        response = self._run(
            {"command": "list", "db_path": str(self.db_path)}
        )
        raw_objects = response.get("objects")
        if not isinstance(raw_objects, list):
            raise MemoryHostError("memory host list response has no objects")

        descriptors: list[StoredExperienceDescriptor] = []
        ignored: list[dict[str, Any]] = []
        for index, raw in enumerate(raw_objects):
            if not isinstance(raw, Mapping):
                ignored.append(
                    {"index": index, "reason": "object entry is not an object"}
                )
                continue
            metadata = raw.get("metadata")
            if not isinstance(metadata, Mapping):
                ignored.append(
                    {"index": index, "reason": "metadata is not an object"}
                )
                continue
            core = metadata.get("core")
            core = core if isinstance(core, Mapping) else {}
            classification = metadata.get("classification")
            label = core.get("label")
            object_id = raw.get("object_id")
            if classification != EXPERIENCE_SCHEMA:
                ignored.append(
                    {
                        "object_id": object_id,
                        "reason": "not a parking experience object",
                    }
                )
                continue
            if (
                not isinstance(label, str)
                or not label.startswith("pexp-")
                or not label.strip()
            ):
                ignored.append(
                    {
                        "object_id": object_id,
                        "reason": "experience metadata label is missing",
                    }
                )
                continue
            if type(object_id) is not int:
                ignored.append(
                    {"object_id": object_id, "reason": "object_id is not an int"}
                )
                continue
            ids = experience_memory_ids(label)
            if ids.object_id != object_id:
                ignored.append(
                    {
                        "object_id": object_id,
                        "experience_id": label,
                        "reason": "object identity does not match the experience",
                    }
                )
                continue
            descriptors.append(
                StoredExperienceDescriptor(
                    experience_id=label,
                    entry_id=ids.entry_id,
                    domain_id=ids.domain_id,
                    object_id=ids.object_id,
                    metadata=dict(metadata),
                )
            )
        return StoredExperienceIndex(
            descriptors=tuple(descriptors),
            skipped_count=int(response.get("skipped_count", 0)),
            ignored=tuple(ignored),
            raw=dict(response),
        )

    def retain_experience(
        self,
        experience: ParkingExperience,
        *,
        if_exists: str = "error",
    ) -> MemoryWriteResult:
        if not isinstance(experience, ParkingExperience):
            raise TypeError("experience must be a ParkingExperience")
        self._require_host()
        try:
            self.db_path.parent.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            raise MemoryHostError(
                f"cannot create memory database directory: {exc}"
            ) from exc
        ids = experience_memory_ids(experience.experience_id)
        response = self._run(
            {
                "command": "retain",
                "db_path": str(self.db_path),
                "entry_id": ids.entry_id,
                "domain_id": ids.domain_id,
                "object_id": ids.object_id,
                "domain_name": EXPERIENCE_DOMAIN_NAME,
                "domain_metadata": _domain_metadata(),
                "object_metadata": experience_memory_metadata(experience),
                "content": experience.canonical_json(),
                "if_exists": if_exists,
            }
        )
        return MemoryWriteResult(
            status=str(response.get("status")),
            already_present=response.get("already_present") is True,
            entry_id=int(response.get("entry_id", ids.entry_id)),
            object_id=int(response.get("object_id", ids.object_id)),
            domain_id=int(response.get("domain_id", ids.domain_id)),
            pid=int(response.get("pid", -1)),
            metadata=dict(response.get("metadata") or {}),
            raw=dict(response),
        )

    def retrieve_experience(
        self,
        ids: ExperienceMemoryIds,
        *,
        expected_experience_id: Optional[str] = None,
    ) -> StoredExperience:
        if not isinstance(ids, ExperienceMemoryIds):
            raise TypeError("ids must be ExperienceMemoryIds")
        response = self._run(
            {
                "command": "retrieve",
                "db_path": str(self.db_path),
                "entry_id": ids.entry_id,
                "domain_id": ids.domain_id,
                "object_id": ids.object_id,
                "domain_name": EXPERIENCE_DOMAIN_NAME,
                "domain_metadata": _domain_metadata(),
            }
        )
        if response.get("metadata_matches_entry") is not True:
            raise MemoryHostError(
                "Agent-Kernel entry metadata does not match object metadata"
            )
        content = response.get("content")
        if not isinstance(content, str):
            raise MemoryHostError("retrieved content is not a string")
        try:
            experience = ParkingExperience.from_dict(json.loads(content))
        except (TypeError, ValueError) as exc:
            raise MemoryHostError(
                f"retrieved content is not a valid ParkingExperience: {exc}"
            ) from exc
        if (
            expected_experience_id is not None
            and experience.experience_id != expected_experience_id
        ):
            raise MemoryHostError(
                "retrieved experience identity does not match the requested one"
            )
        if dict(response.get("metadata") or {}) != experience.to_memory_metadata():
            raise MemoryHostError(
                "stored Memory metadata does not match the experience content"
            )
        return StoredExperience(
            experience=experience,
            content=content,
            metadata=dict(response.get("metadata") or {}),
            entry_metadata=dict(response.get("entry_metadata") or {}),
            entry_id=int(response.get("entry_id", ids.entry_id)),
            object_id=int(response.get("object_id", ids.object_id)),
            domain_id=int(response.get("domain_id", ids.domain_id)),
            pid=int(response.get("pid", -1)),
            raw=dict(response),
        )

    def remove_object(self, object_id: int) -> Mapping[str, Any]:
        return self._run(
            {
                "command": "remove_object",
                "db_path": str(self.db_path),
                "object_id": int(object_id),
            }
        )

    # ------------------------------------------------------------------ #
    # Unified episodes (CAP-SIM-LOOP-14-WP1): same host, same protocol,
    # distinct domain/classification. No second storage service.
    # ------------------------------------------------------------------ #

    def retain_unified_episode(
        self,
        episode: UnifiedEpisode,
        *,
        if_exists: str = "error",
    ) -> MemoryWriteResult:
        if not isinstance(episode, UnifiedEpisode):
            raise TypeError("episode must be a UnifiedEpisode")
        self._require_host()
        try:
            self.db_path.parent.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            raise MemoryHostError(
                f"cannot create memory database directory: {exc}"
            ) from exc
        ids = episode_memory_ids(episode.episode_id)
        response = self._run(
            {
                "command": "retain",
                "db_path": str(self.db_path),
                "entry_id": ids.entry_id,
                "domain_id": ids.domain_id,
                "object_id": ids.object_id,
                "domain_name": EPISODE_DOMAIN_NAME,
                "domain_metadata": _episode_domain_metadata(),
                "object_metadata": episode.to_memory_metadata(),
                "content": episode.canonical_json(),
                "if_exists": if_exists,
            }
        )
        return MemoryWriteResult(
            status=str(response.get("status")),
            already_present=response.get("already_present") is True,
            entry_id=int(response.get("entry_id", ids.entry_id)),
            object_id=int(response.get("object_id", ids.object_id)),
            domain_id=int(response.get("domain_id", ids.domain_id)),
            pid=int(response.get("pid", -1)),
            metadata=dict(response.get("metadata") or {}),
            raw=dict(response),
        )

    def retrieve_unified_episode(
        self,
        ids: ExperienceMemoryIds,
        *,
        expected_episode_id: Optional[str] = None,
    ) -> StoredEpisode:
        if not isinstance(ids, ExperienceMemoryIds):
            raise TypeError("ids must be ExperienceMemoryIds")
        response = self._run(
            {
                "command": "retrieve",
                "db_path": str(self.db_path),
                "entry_id": ids.entry_id,
                "domain_id": ids.domain_id,
                "object_id": ids.object_id,
                "domain_name": EPISODE_DOMAIN_NAME,
                "domain_metadata": _episode_domain_metadata(),
            }
        )
        if response.get("metadata_matches_entry") is not True:
            raise MemoryHostError(
                "Agent-Kernel entry metadata does not match object metadata"
            )
        content = response.get("content")
        if not isinstance(content, str):
            raise MemoryHostError("retrieved content is not a string")
        try:
            episode = UnifiedEpisode.from_dict(json.loads(content))
        except (TypeError, ValueError) as exc:
            raise MemoryHostError(
                f"retrieved content is not a valid UnifiedEpisode: {exc}"
            ) from exc
        if (
            expected_episode_id is not None
            and episode.episode_id != expected_episode_id
        ):
            raise MemoryHostError(
                "retrieved episode identity does not match the requested one"
            )
        if dict(response.get("metadata") or {}) != episode.to_memory_metadata():
            raise MemoryHostError(
                "stored Memory metadata does not match the episode content"
            )
        return StoredEpisode(
            episode=episode,
            content=content,
            metadata=dict(response.get("metadata") or {}),
            entry_metadata=dict(response.get("entry_metadata") or {}),
            entry_id=int(response.get("entry_id", ids.entry_id)),
            object_id=int(response.get("object_id", ids.object_id)),
            domain_id=int(response.get("domain_id", ids.domain_id)),
            pid=int(response.get("pid", -1)),
            raw=dict(response),
        )
