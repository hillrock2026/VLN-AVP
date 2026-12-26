"""CAP-09A-02 retrieval, scene matching, and ranking tests.

Matching tests use synthetic SceneContext values. Persistence/filtering
tests use a fake Memory client; the real SQLite/MemoryService path is
covered by the integration suite.
"""

from __future__ import annotations

import copy
import json
from dataclasses import replace
from pathlib import Path

import pytest

from vln.memory import (
    MATCH_EXACT,
    MATCH_INCOMPATIBLE,
    MATCH_PARTIAL,
    MATCH_STRONG,
    AgentKernelMemoryClient,
    ExperienceMemoryIds,
    ExperienceRetrieval,
    MemoryHostError,
    MemoryObjectNotFound,
    ParkingExperienceMatch,
    ParkingSceneQuery,
    SceneContext,
    StoredExperience,
    StoredExperienceDescriptor,
    StoredExperienceIndex,
    build_parking_experience,
    experience_memory_ids,
    invalidate_experience,
    match_parking_scene,
    rank_experience_matches,
    retrieve_parking_experiences,
)

FIXTURE = Path(__file__).parents[1] / "fixtures" / "vln-avp-cap-08c-02-experience.json"


def _real_experience():
    result = copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))
    return build_parking_experience(result, result_path=str(FIXTURE))


def _scene(
    *,
    map_name: str | None = "Carla/Maps/UndergroundCarPark",
    target_type: str | None = "parking_bay",
    parking_type: str | None = None,
    obstacle: dict | None = None,
    environment: dict | None = None,
) -> SceneContext:
    return SceneContext(
        map_name=map_name,
        parking_type=parking_type,
        target_type=target_type,
        obstacle_condition=(
            obstacle
            if obstacle is not None
            else {
                "parked_obstacle_actor_id": 805,
                "static_obstacle_point_count": 29,
                "recovery_used": False,
                "collision_event_count": 0,
                "collision_evidence_gap": False,
            }
        ),
        environment_features=(
            environment
            if environment is not None
            else {
                "bay_id": "bay03",
                "slot_node_id": "park_slot",
                "approach_node_id": "park_entry",
            }
        ),
    )


def _query(scene: SceneContext) -> ParkingSceneQuery:
    return ParkingSceneQuery.from_scene_context(scene)


def test_identical_known_scene_is_exact() -> None:
    scene = _scene(parking_type="perpendicular")
    match = match_parking_scene(_query(scene), scene)
    assert match.level == MATCH_EXACT
    assert match.conflicting_fields == ()
    assert "map_name" in match.matched_fields
    assert "target_type" in match.matched_fields
    assert "parking_type" in match.matched_fields
    assert match.score > 0


def test_map_and_target_match_but_unknown_parking_type_is_strong() -> None:
    match = match_parking_scene(_query(_scene()), _scene())
    assert match.level == MATCH_STRONG
    assert "parking_type" in match.unknown_fields
    assert "parking_type" not in match.matched_fields
    assert "unknown" in match.reason


def test_target_type_conflict_is_incompatible() -> None:
    stored = _scene(target_type="parking_bay")
    current = _scene(target_type="roadside")
    match = match_parking_scene(_query(current), stored)
    assert match.level == MATCH_INCOMPATIBLE
    assert "target_type" in match.conflicting_fields
    assert "target_type" not in match.matched_fields


def test_map_conflict_is_incompatible() -> None:
    stored = _scene(map_name="Carla/Maps/UndergroundCarPark")
    current = _scene(map_name="Carla/Maps/OtherMap")
    match = match_parking_scene(_query(current), stored)
    assert match.level == MATCH_INCOMPATIBLE
    assert "map_name" in match.conflicting_fields


def test_parking_type_unknown_is_never_a_match() -> None:
    stored = _scene(parking_type=None)
    current = _scene(parking_type="parallel")
    match = match_parking_scene(_query(current), stored)
    assert "parking_type" in match.unknown_fields
    assert "parking_type" not in match.matched_fields
    assert match.level == MATCH_STRONG


def test_obstacle_condition_unknown_is_never_a_match() -> None:
    stored = _scene(obstacle={})
    current = _scene(
        obstacle={"recovery_used": False, "collision_event_count": 0}
    )
    match = match_parking_scene(_query(current), stored)
    assert "obstacle_condition.recovery_used" in match.unknown_fields
    assert "obstacle_condition.recovery_used" not in match.matched_fields
    assert match.level == MATCH_PARTIAL


def test_obstacle_condition_conflict_is_incompatible() -> None:
    stored = _scene(
        obstacle={
            "parked_obstacle_actor_id": 805,
            "static_obstacle_point_count": 29,
            "recovery_used": False,
            "collision_event_count": 0,
            "collision_evidence_gap": False,
        }
    )
    current = _scene(
        obstacle={
            "parked_obstacle_actor_id": 805,
            "static_obstacle_point_count": 29,
            "recovery_used": True,
            "collision_event_count": 0,
            "collision_evidence_gap": False,
        }
    )
    match = match_parking_scene(_query(current), stored)
    assert match.level == MATCH_INCOMPATIBLE
    assert "obstacle_condition.recovery_used" in match.conflicting_fields


def test_partial_current_scene_matches_only_partially() -> None:
    stored = _scene()
    current = _scene(target_type=None)
    match = match_parking_scene(_query(current), stored)
    assert match.level == MATCH_PARTIAL
    assert "target_type" in match.unknown_fields


def test_all_unknown_scene_is_partial_and_matches_nothing() -> None:
    stored = _scene()
    current = ParkingSceneQuery(
        map_name=None,
        target_type=None,
        parking_type=None,
        obstacle_condition={},
        environment_features={},
    )
    match = match_parking_scene(current, stored)
    assert match.level == MATCH_PARTIAL
    assert match.matched_fields == ()
    assert "map_name" in match.unknown_fields
    assert "target_type" in match.unknown_fields


def test_high_confidence_experience_does_not_override_scene_mismatch() -> None:
    stored = _scene(map_name="Carla/Maps/UndergroundCarPark")
    current = _scene(map_name="Carla/Maps/DifferentMap")
    match = match_parking_scene(_query(current), stored)
    assert match.level == MATCH_INCOMPATIBLE
    # match_parking_scene has no confidence input at all.
    assert match.score == 0.0


class _FakeClient:
    available = True

    def __init__(
        self,
        entries: list,
        *,
        db_path: Path | None = None,
        unavailable: bool = False,
    ) -> None:
        self.entries = entries
        self.db_path = db_path or Path(__file__)
        self.available = not unavailable

    def list_stored_experiences(self) -> StoredExperienceIndex:
        descriptors = []
        for experience in self.entries:
            if isinstance(experience, Exception):
                continue
            ids = experience_memory_ids(experience.experience_id)
            descriptors.append(
                StoredExperienceDescriptor(
                    experience_id=experience.experience_id,
                    entry_id=ids.entry_id,
                    domain_id=ids.domain_id,
                    object_id=ids.object_id,
                    metadata=experience.to_memory_metadata(),
                )
            )
        return StoredExperienceIndex(
            descriptors=tuple(descriptors),
            skipped_count=0,
            ignored=(),
            raw={"ok": True},
        )

    def retrieve_experience(
        self, ids: ExperienceMemoryIds, *, expected_experience_id=None
    ) -> StoredExperience:
        for experience in self.entries:
            if isinstance(experience, Exception):
                continue
            if experience.experience_id != expected_experience_id:
                continue
            experience_ids = experience_memory_ids(experience.experience_id)
            if experience_ids.object_id != ids.object_id:
                continue
            return StoredExperience(
                experience=experience,
                content=experience.canonical_json(),
                metadata=experience.to_memory_metadata(),
                entry_metadata=experience.to_memory_metadata(),
                entry_id=ids.entry_id,
                object_id=ids.object_id,
                domain_id=ids.domain_id,
                pid=1,
                raw={"ok": True},
            )
        raise MemoryObjectNotFound("missing")


def _with_scene(experience, scene: SceneContext, suffix: str):
    return replace(
        experience,
        experience_id=f"pexp-test-{suffix}",
        scene=scene,
    )


def test_retrieval_filters_candidate_invalidated_and_corrupt() -> None:
    real = _real_experience()
    candidate = replace(
        build_parking_experience(
            copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))
            | {"final": None},
            result_path=str(FIXTURE),
        ),
        experience_id="pexp-test-candidate",
    )
    invalidated = invalidate_experience(
        _with_scene(real, real.scene, "invalidated"),
        "superseded by a new bay layout",
    )
    client = _FakeClient([real, candidate, invalidated])

    result = retrieve_parking_experiences(_query(real.scene), client=client)

    assert result.status == "matched"
    assert [match.experience.experience_id for match in result.matches] == [
        real.experience_id
    ]
    reasons = {
        item.get("experience_id"): item["reason"]
        for item in result.diagnostics["excluded"]
    }
    assert reasons[candidate.experience_id].startswith("experience_status=")
    assert reasons[invalidated.experience_id] == "experience_status=invalidated"
    assert result.diagnostics["valid_count"] == 1


def test_retrieval_excludes_an_object_that_cannot_be_read() -> None:
    real = _real_experience()
    broken = _with_scene(real, real.scene, "broken")

    class _BrokenClient(_FakeClient):
        def retrieve_experience(self, ids, *, expected_experience_id=None):
            if expected_experience_id == broken.experience_id:
                raise MemoryHostError("stored object failed validation")
            return super().retrieve_experience(
                ids, expected_experience_id=expected_experience_id
            )

    result = retrieve_parking_experiences(
        _query(real.scene), client=_BrokenClient([real, broken])
    )
    assert result.status == "matched"
    assert [m.experience.experience_id for m in result.matches] == [
        real.experience_id
    ]
    assert any(
        item.get("experience_id") == broken.experience_id
        and "retrieval_or_content_invalid" in item["reason"]
        for item in result.diagnostics["excluded"]
    )


def test_retrieval_sorts_by_level_then_score_then_id() -> None:
    real = _real_experience()
    exact_scene = _scene(parking_type="perpendicular")
    strong_scene = _scene()
    partial_scene = _scene(target_type=None)
    incompatible_scene = _scene(map_name="Carla/Maps/OtherMap")
    exact = _with_scene(real, exact_scene, "exact")
    strong = _with_scene(real, strong_scene, "strong")
    partial = _with_scene(real, partial_scene, "partial")
    incompatible = _with_scene(real, incompatible_scene, "incompatible")
    client = _FakeClient([incompatible, partial, strong, exact])

    result = retrieve_parking_experiences(
        _query(exact_scene), client=client, limit=3
    )

    assert [m.match.level for m in result.matches] == [
        MATCH_EXACT,
        MATCH_STRONG,
        MATCH_PARTIAL,
        MATCH_INCOMPATIBLE,
    ]
    assert [m.experience.experience_id for m in result.decision_matches] == [
        exact.experience_id,
        strong.experience_id,
    ]
    ranked = rank_experience_matches(
        tuple(
            ParkingExperienceMatch(
                experience=item.experience, match=item.match
            )
            for item in result.matches
        )
    )
    assert tuple(m.experience.experience_id for m in ranked) == tuple(
        m.experience.experience_id for m in result.matches
    )


def test_retrieval_degrades_without_memory_or_database(tmp_path) -> None:
    real = _real_experience()
    unavailable = _FakeClient([real], unavailable=True)
    no_match = retrieve_parking_experiences(
        _query(real.scene), client=unavailable
    )
    assert no_match.status == "memory_unavailable"
    assert no_match.matches == ()

    missing_db = _FakeClient([real], db_path=tmp_path / "missing.sqlite3")
    missing = retrieve_parking_experiences(
        _query(real.scene), client=missing_db
    )
    assert missing.status == "no_experience"
    assert missing.matches == ()

    empty = retrieve_parking_experiences(
        _query(real.scene), client=_FakeClient([])
    )
    assert empty.status == "no_experience"


def test_decision_injection_is_capped_at_three_most_relevant() -> None:
    real = _real_experience()
    scene = _scene(parking_type="perpendicular")
    experiences = [
        _with_scene(real, scene, f"multi-{index}") for index in range(4)
    ]
    client = _FakeClient(experiences)
    result = retrieve_parking_experiences(_query(scene), client=client, limit=3)

    assert len(result.matches) == 4
    assert len(result.decision_matches) == 3
    # The ranking is deterministic, not recency- or confidence-based.
    expected = sorted(
        (match.experience.experience_id for match in result.matches)
    )[:3]
    assert sorted(
        match.experience.experience_id for match in result.decision_matches
    ) == expected


def test_partial_only_match_is_not_eligible_for_injection() -> None:
    real = _real_experience()
    partial = _with_scene(
        real, _scene(target_type=None), "partial-only"
    )
    result = retrieve_parking_experiences(
        _query(_scene()), client=_FakeClient([partial])
    )
    assert result.status == "no_match"
    assert result.matches[0].match.level == MATCH_PARTIAL
    assert result.decision_matches == ()


def test_no_exact_or_strong_match_is_no_match() -> None:
    real = _real_experience()
    current = _scene(map_name="Carla/Maps/OtherMap")
    result = retrieve_parking_experiences(_query(current), client=_FakeClient([real]))
    assert result.status == "no_match"
    assert result.decision_matches == ()
    assert result.matches[0].match.level == MATCH_INCOMPATIBLE
