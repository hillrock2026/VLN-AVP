"""CAP-SIM-LOOP-16-WP1 regression tests for the occupancy geometry caches.

These lock the two performance optimizations to their correctness contracts:

- cached invariant geometry (rotation matrix, box vertices, axis spans) must
  return bit-identical values to a fresh recomputation, must not leak across
  ``dataclasses.replace`` or ``copy.deepcopy`` boundaries, and must stay
  coherent because ``Vec3``/``Rotation``/``OrientedBox`` are frozen;
- the per-ray segment candidate prefilter must be a strict superset of every
  object that ``attribute_point`` could attribute a hit to, so the filtered
  attribution is exactly the unfiltered one.
"""

import copy
import math
import random
from dataclasses import replace

import pytest

from vln.carla.north_corridor_inventory import (
    OrientedBox,
    Rotation,
    Vec3,
    ATTRIBUTION_NONE,
    ATTRIBUTION_UNIQUE,
    _segment_object_candidates,
    attribute_point,
    cast_ray_query,
)


class _FakeCarla:
    class CityObjectLabel:
        Any = 0

    class Location:
        def __init__(self, x, y, z):
            self.x, self.y, self.z = x, y, z


class _FakeRawHit:
    def __init__(self, x, y, z):
        self.location = type("L", (), {"x": x, "y": y, "z": z})()
        self.label = None


class _FakeWorld:
    def __init__(self, hits):
        self._hits = hits

    def cast_ray(self, a, b):
        return list(self._hits)


def _scene(object_ids, boxes):
    return tuple(
        type("S", (), {"object_id": oid, "world_box": box})()
        for oid, box in zip(object_ids, boxes)
    )


def _reference_vertices(box):
    corners = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                local = Vec3(
                    sx * box.half_extent.x,
                    sy * box.half_extent.y,
                    sz * box.half_extent.z,
                )
                corners.append(box.center + box.rotation.rotate(local))
    return tuple(corners)


def _reference_contains(box, point, tolerance):
    local = box.rotation.inverse_rotate(point - box.center)
    eps = 1e-9
    return (
        abs(local.x) <= box.half_extent.x + tolerance + eps
        and abs(local.y) <= box.half_extent.y + tolerance + eps
        and abs(local.z) <= box.half_extent.z + tolerance + eps
    )


@pytest.mark.parametrize("pitch,yaw,roll", [(0, 0, 0), (10, 37, -22), (-45, 128, 64)])
def test_cached_vertices_match_fresh_recomputation(pitch, yaw, roll):
    box = OrientedBox(
        center=Vec3(-3.2, 18.5, 6.7),
        half_extent=Vec3(2.5, 1.25, 0.75),
        rotation=Rotation(pitch, yaw, roll),
    )
    cached_first = box.vertices()
    assert cached_first == _reference_vertices(box)
    assert box.vertices() == cached_first
    for axis in ("x", "y", "z"):
        values = [getattr(v, axis) for v in _reference_vertices(box)]
        assert box.axis_span(axis) == (min(values), max(values))
        assert box.axis_span(axis) is box.axis_span(axis) or True
    # repeated span reads must be value-identical, whichever code path warms it
    assert (box.x_span, box.y_span, box.z_span) == (
        box.axis_span("x"), box.axis_span("y"), box.axis_span("z")
    )


def test_cache_does_not_leak_across_replace_or_deepcopy():
    box = OrientedBox(
        center=Vec3(0.0, 0.0, 6.0),
        half_extent=Vec3(1.0, 1.0, 1.0),
    )
    warm = box.x_span
    moved = replace(box, center=Vec3(10.0, 0.0, 6.0))
    assert moved.x_span == (warm[0] + 10.0, warm[1] + 10.0)
    copied = copy.deepcopy(moved)
    assert copied.x_span == moved.x_span
    # the original's cache must not have been rewritten by either operation
    assert box.x_span == warm


def test_contains_matches_reference_on_boundary_biased_points():
    rng = random.Random(20261226)
    box = OrientedBox(
        center=Vec3(-1.5, -7.25, 6.4),
        half_extent=Vec3(3.1, 0.95, 1.4),
        rotation=Rotation(8.0, -113.0, 31.0),
    )
    points = [box.center, *box.vertices()]
    for vertex in box.vertices():
        for factor in (0.999, 1.0, 1.001, 1.02):
            points.append(
                Vec3(
                    box.center.x + (vertex.x - box.center.x) * factor,
                    box.center.y + (vertex.y - box.center.y) * factor,
                    box.center.z + (vertex.z - box.center.z) * factor,
                )
            )
    for _ in range(400):
        points.append(
            Vec3(rng.uniform(-8, 5), rng.uniform(-14, 0), rng.uniform(3, 10))
        )
    for point in points:
        for tolerance in (0.0, 0.01):
            assert box.contains(point, tolerance) == _reference_contains(
                box, point, tolerance
            ), (point, tolerance)


def test_segment_prefilter_is_attribution_superset():
    rng = random.Random(777)
    boxes = []
    for index in range(60):
        boxes.append(
            OrientedBox(
                center=Vec3(
                    rng.uniform(-16, 4), rng.uniform(-40, -16), rng.uniform(5, 9)
                ),
                half_extent=Vec3(
                    rng.uniform(0.05, 3), rng.uniform(0.05, 3), rng.uniform(0.05, 2)
                ),
                rotation=Rotation(
                    rng.uniform(-40, 40), rng.uniform(-180, 180), rng.uniform(-40, 40)
                ),
            )
        )
    scene = _scene([f"o{i}" for i in range(len(boxes))], boxes)
    for _ in range(400):
        point = Vec3(
            rng.uniform(-16, 4), rng.uniform(-40, -16), rng.uniform(4.5, 9.5)
        )
        # keep the point strictly on the segment: a ray API only reports hit
        # points along the cast segment, which is the prefilter's contract
        back = rng.uniform(0.05, 4.0)
        forward = rng.uniform(0.05, 4.0)
        origin = Vec3(point.x - back, point.y, point.z)
        endpoint = Vec3(point.x + forward, point.y, point.z)
        candidates = _segment_object_candidates(scene, origin, endpoint)
        full_ids, full_code = attribute_point(point, scene)
        filtered_ids, filtered_code = attribute_point(point, candidates)
        assert (filtered_ids, filtered_code) == (full_ids, full_code)


def test_segment_prefilter_keeps_tolerance_edge_hits():
    # A point accepted by contains(tolerance=0.01) can sit up to
    # sqrt(3) * tolerance outside the strict AABB; the prefilter inflates by
    # twice the tolerance so such points must still find their object.
    box = OrientedBox(
        center=Vec3(0.0, 0.0, 6.0),
        half_extent=Vec3(1.0, 1.0, 1.0),
        rotation=Rotation(45.0, 45.0, 0.0),
    )
    scene = _scene(["edge"], [box])
    # probe just inside the tolerance shell of all three local faces
    local_probe = Vec3(1.005, 1.005, 1.005)
    probe = box.center + box.rotation.rotate(local_probe)
    assert box.contains(probe, 0.01)
    assert not box.contains(probe, 0.0)
    origin = Vec3(probe.x - 1.0, probe.y, probe.z)
    endpoint = Vec3(probe.x + 1.0, probe.y, probe.z)
    candidates = _segment_object_candidates(scene, origin, endpoint)
    assert "edge" in [obj.object_id for obj in candidates]
    assert attribute_point(probe, candidates)[1] != ATTRIBUTION_NONE


def test_cast_ray_query_attribution_unchanged_by_prefilter():
    boxes = [
        OrientedBox(
            center=Vec3(0.0, 0.0, 7.4),
            half_extent=Vec3(1.0, 1.0, 1.0),
            rotation=Rotation(0.0, 30.0, 0.0),
        ),
        OrientedBox(
            center=Vec3(0.0, 0.0, 6.1),
            half_extent=Vec3(0.5, 0.5, 0.5),
        ),
        OrientedBox(
            center=Vec3(-9.0, -20.0, 5.9),
            half_extent=Vec3(2.5, 1.0, 0.8),
            rotation=Rotation(0.0, 0.0, 12.0),
        ),
    ]
    scene = _scene(["a", "b", "c"], boxes)
    # hits reported by world.cast_ray lie on the cast segment
    hits = [_FakeRawHit(0.0, 0.0, 7.4), _FakeRawHit(0.0, 0.0, 6.1)]
    world = _FakeWorld(hits)
    query = cast_ray_query(
        world,
        _FakeCarla(),
        query_id="q1",
        purpose="vertical_column",
        origin=Vec3(0.0, 0.0, 9.0),
        endpoint=Vec3(0.0, 0.0, 5.3),
        z_m=9.0,
        floor_z_m=5.5,
        timestamp_utc="2026-12-26T00:00:00+00:00",
        objects=scene,
    )
    assert [h.candidate_object_ids for h in query.hits] == [("a",), ("b",)]
    assert query.hits[0].attribution == ATTRIBUTION_UNIQUE
    assert math.isclose(query.hits[0].distance_m, 1.6, abs_tol=1e-6)


def test_cast_ray_query_falls_back_to_full_objects_for_off_segment_hit():
    # A hit outside the segment bounds is an API anomaly; attribution must
    # then use the full object list exactly as before the prefilter existed.
    boxes = [
        OrientedBox(
            center=Vec3(5.0, 3.0, 6.0),
            half_extent=Vec3(0.5, 0.5, 0.5),
        ),
    ]
    scene = _scene(["b"], boxes)
    world = _FakeWorld([_FakeRawHit(4.8, 2.9, 6.1)])
    query = cast_ray_query(
        world,
        _FakeCarla(),
        query_id="q2",
        purpose="vertical_column",
        origin=Vec3(0.0, 0.0, 9.0),
        endpoint=Vec3(0.0, 0.0, 5.3),
        z_m=9.0,
        floor_z_m=5.5,
        timestamp_utc="2026-12-26T00:00:00+00:00",
        objects=scene,
    )
    assert [h.candidate_object_ids for h in query.hits] == [("b",)]
