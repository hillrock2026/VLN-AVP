"""Canonical scene identity for one live CARLA evidence observation.

Every evidence producer in a single observation -- the scene evidence bundle,
the occupancy grid, the planning provenance and the re-observation result --
must reference the *same* scene identity. Previously each producer assembled
its own identifier from a different namespace (map+actor in the bundle,
actor+trial in occupancy, ``<base>:round-N`` in the plan), so one valid
observation looked like three disagreeing scenes.

This module is the single production identity producer. It derives one identity
from the real CARLA map name, the real Ego actor id and the observation task's
run token, and the caller passes it explicitly to every producer in that run.

The identity is stable for the whole observation. The frame-scoped
``scene_revision`` stays a separate value supplied by the occupancy capture, so
a re-observation of the same scene at a new frame keeps the identity while
carrying a new revision.
"""

from __future__ import annotations

import hashlib
import re
from dataclasses import dataclass

SCENE_IDENTITY_SCHEMA = "vln.carla.scene_identity.v1"
SCENE_IDENTITY_PREFIX = "cap17"
_MAP_SLUG_LIMIT = 48


class SceneIdentityError(ValueError):
    """A canonical scene identity cannot be produced from the given context."""


def _require_text(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise SceneIdentityError(f"{name} must be a non-blank string")
    return value.strip()


def map_identity_token(map_name: str) -> str:
    """A stable, filesystem-safe token for a real CARLA map name."""

    normalized = _require_text(map_name, "map_name").replace("\\", "/").strip("/")
    if not normalized:
        raise SceneIdentityError("map_name must contain a map")
    digest = hashlib.sha256(normalized.encode("utf-8")).hexdigest()[:10]
    slug = re.sub(r"[^0-9A-Za-z]+", "-", normalized).strip("-").lower()
    slug = slug[:_MAP_SLUG_LIMIT].strip("-") or "map"
    return f"{slug}-{digest}"


@dataclass(frozen=True)
class CanonicalSceneIdentity:
    """The one scene identity shared by every producer in an observation."""

    scene_id: str
    map_name: str
    map_token: str
    ego_actor_id: int
    run_token: str
    schema: str = SCENE_IDENTITY_SCHEMA

    def to_metadata(self) -> dict:
        return {
            "schema": self.schema,
            "scene_id": self.scene_id,
            "map_name": self.map_name,
            "map_token": self.map_token,
            "ego_actor_id": self.ego_actor_id,
            "run_token": self.run_token,
        }


def build_canonical_scene_identity(
    *,
    map_name: str,
    ego_actor_id: int,
    run_token: str,
) -> CanonicalSceneIdentity:
    """Build the canonical identity once, from the real runtime context.

    Missing or unparsable inputs raise :class:`SceneIdentityError` so callers
    fail closed instead of silently inventing an identity.
    """

    map_name = _require_text(map_name, "map_name")
    run_token = _require_text(run_token, "run_token")
    if type(ego_actor_id) is not int or ego_actor_id < 0:
        raise SceneIdentityError("ego_actor_id must be a non-negative int")
    token = map_identity_token(map_name)
    scene_id = (
        f"{SCENE_IDENTITY_PREFIX}:{token}:{int(ego_actor_id)}:{run_token}"
    )
    return CanonicalSceneIdentity(
        scene_id=scene_id,
        map_name=map_name,
        map_token=token,
        ego_actor_id=int(ego_actor_id),
        run_token=run_token,
    )


__all__ = [
    "CanonicalSceneIdentity",
    "SCENE_IDENTITY_PREFIX",
    "SCENE_IDENTITY_SCHEMA",
    "SceneIdentityError",
    "build_canonical_scene_identity",
    "map_identity_token",
]