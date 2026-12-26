"""CAP-18.03-08-39-D2: episode-scoped deterministic computation cache.

Only pure, deterministic geometry/preview computations are cached.  Freshness,
authorization and dynamic state are never cached; callers must still run the
production evidence-validity gate before accepting any result.
"""

from __future__ import annotations

import copy
import hashlib
import json
import time
from contextlib import contextmanager
from contextvars import ContextVar
from typing import Any, Callable, Optional

__all__ = [
    "CACHE_ALGORITHM_VERSION",
    "DeterministicCache",
    "cache_disabled",
    "current_cache",
    "deterministic_cache_scope",
]

CACHE_ALGORITHM_VERSION = "cap18_03_08_39_d2.v1"


def _key_hash(payload: Any) -> str:
    encoded = json.dumps(
        payload, sort_keys=True, separators=(",", ":"), default=repr
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


class DeterministicCache:
    def __init__(
        self,
        episode_id: str,
        *,
        version: str = CACHE_ALGORITHM_VERSION,
        max_entries: int = 20000,
    ):
        if not isinstance(episode_id, str) or not episode_id.strip():
            raise ValueError("episode_id must be a non-blank str")
        self.episode_id = episode_id
        self.version = str(version)
        self.max_entries = int(max_entries)
        self._entries: dict[tuple[str, str], tuple[Any, float]] = {}
        self.stats = {
            "hits": 0,
            "misses": 0,
            "entries": 0,
            "evictions": 0,
            "saved_ms": 0.0,
            "compute_ms": 0.0,
            "hit_ms": 0.0,
            "by_namespace": {},
        }

    def _namespace_stats(self, namespace: str) -> dict:
        return self.stats["by_namespace"].setdefault(
            namespace,
            {
                "hits": 0,
                "misses": 0,
                "saved_ms": 0.0,
                "compute_ms": 0.0,
            },
        )

    def get_or_compute(
        self,
        namespace: str,
        key_payload: Any,
        compute: Callable[[], Any],
    ) -> tuple[Any, bool, float]:
        fingerprint = _key_hash(
            {
                "namespace": namespace,
                "episode_id": self.episode_id,
                "version": self.version,
                "key": key_payload,
            }
        )
        key = (namespace, fingerprint)
        if key in self._entries:
            start_ns = time.monotonic_ns()
            value, original_compute_ms = self._entries[key]
            copied = copy.deepcopy(value)
            hit_ms = (time.monotonic_ns() - start_ns) / 1e6
            self.stats["hits"] += 1
            self.stats["saved_ms"] += original_compute_ms
            self.stats["hit_ms"] += hit_ms
            bucket = self._namespace_stats(namespace)
            bucket["hits"] += 1
            bucket["saved_ms"] += original_compute_ms
            return copied, True, original_compute_ms
        start_ns = time.monotonic_ns()
        value = compute()
        compute_ms = (time.monotonic_ns() - start_ns) / 1e6
        self.stats["misses"] += 1
        self.stats["compute_ms"] += compute_ms
        bucket = self._namespace_stats(namespace)
        bucket["misses"] += 1
        bucket["compute_ms"] += compute_ms
        if len(self._entries) >= self.max_entries:
            # Simple deterministic eviction: drop the oldest inserted key.
            oldest = next(iter(self._entries))
            self._entries.pop(oldest, None)
            self.stats["evictions"] += 1
        self._entries[key] = (copy.deepcopy(value), compute_ms)
        self.stats["entries"] = len(self._entries)
        return value, False, compute_ms

    def to_metadata(self) -> dict:
        return {
            "schema": "cap18_03_08_39_d2.cache_stats.v1",
            "episode_id": self.episode_id,
            "algorithm_version": self.version,
            "hits": self.stats["hits"],
            "misses": self.stats["misses"],
            "entries": self.stats["entries"],
            "evictions": self.stats["evictions"],
            "saved_ms": round(self.stats["saved_ms"], 3),
            "compute_ms": round(self.stats["compute_ms"], 3),
            "hit_ms": round(self.stats["hit_ms"], 3),
            "by_namespace": {
                key: {
                    "hits": value["hits"],
                    "misses": value["misses"],
                    "saved_ms": round(value["saved_ms"], 3),
                    "compute_ms": round(value["compute_ms"], 3),
                }
                for key, value in sorted(self.stats["by_namespace"].items())
            },
        }


_ACTIVE_CACHE: ContextVar[Optional[DeterministicCache]] = ContextVar(
    "cap39_d2_deterministic_cache", default=None
)


def current_cache() -> Optional[DeterministicCache]:
    return _ACTIVE_CACHE.get()


@contextmanager
def deterministic_cache_scope(
    episode_id: Optional[str] = None,
    *,
    enabled: bool = True,
    version: str = CACHE_ALGORITHM_VERSION,
    cache: Optional[DeterministicCache] = None,
):
    if not enabled:
        cache_obj = None
    elif cache is not None:
        cache_obj = cache
    else:
        if not isinstance(episode_id, str) or not episode_id.strip():
            raise ValueError(
                "episode_id is required when enabling deterministic cache"
            )
        cache_obj = DeterministicCache(episode_id, version=version)
    token = _ACTIVE_CACHE.set(cache_obj)
    try:
        yield cache_obj
    finally:
        _ACTIVE_CACHE.reset(token)


@contextmanager
def cache_disabled():
    token = _ACTIVE_CACHE.set(None)
    try:
        yield None
    finally:
        _ACTIVE_CACHE.reset(token)
