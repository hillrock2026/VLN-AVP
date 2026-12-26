"""Tests for the read-only north-corridor measurement logic.

These tests do not require CARLA. Runtime collectors are exercised only through
duck-typed fakes; the arithmetic, parsing and classification boundaries are the
real targets.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from vln.carla.north_corridor_inventory import (
    ATTRIBUTION_AMBIGUOUS,
    ATTRIBUTION_UNIQUE,
    ATTRIBUTION_UNIQUE_DOMINANT,
    CLASS_KNOWN_CLEAR_AT_TESTED_HEIGHT,
    CLASS_KNOWN_OBSTACLE,
    CLASS_UNKNOWN,
    PHYSICAL_NON_VOLUMETRIC,
    PHYSICAL_RAY_CONFIRMED,
    PHYSICAL_GROUND_SURFACE,
    RELATION_ABOVE_VEHICLE_BODY,
    RELATION_GROUND_SURFACE,
    RELATION_NON_VOLUMETRIC,
    RELATION_OVERLAPS_VEHICLE_BODY,
    OrientedBox,
    RayHit,
    RayQuery,
    Rotation,
    SceneObject,
    Vec3,
    assess_continuous_boundary,
    attribute_point,
    classify_ray_query,
    classify_scene_object,
    merge_sampled_runs,
    parse_ray_hits,
    scene_object_to_metadata,
    unreal_cm_to_m,
    vehicle_z_band_from_measured_bbox,
    world_box_from_local,
)

STAMP = "2026-11-14T00:00:00+00:00"
FLOOR_Z = 5.8


def _band():
    return vehicle_z_band_from_measured_bbox(
        origin_z_m=5.785881042480469,
        bbox_offset_z_m=0.7627836465835571,
        half_height_m=0.7701568603515625,
        floor_z_m=FLOOR_Z,
        source="test measured bbox",
    )


def _object(
    object_id: str,
    center: tuple[float, float, float],
    half_extent: tuple[float, float, float],
) -> SceneObject:
    box = OrientedBox(Vec3(*center), Vec3(*half_extent))
    return SceneObject(
        object_id=object_id,
        name=object_id,
        object_type="TEST",
        source_api="test",
        transform_location=box.center,
        transform_rotation=Rotation(),
        transform_scale=None,
        local_box=None,
        world_box=box,
        collision_enabled=None,
        collision_note="test object",
    )


def _query(
    x: float,
    *,
    hit: bool,
    z: float = 6.5,
    purpose: str = "x_sweep",
    window: tuple[float, float] | None = None,
    hits: tuple[RayHit, ...] | None = None,
    error: str | None = None,
) -> RayQuery:
    origin = Vec3(x, -9.2, z)
    endpoint = Vec3(x, -12.8, z)
    if hits is None:
        if hit:
            hits = (
                RayHit(
                    location=Vec3(x, -11.0, z),
                    label=None,
                    label_repr="NONE",
                    distance_m=1.8,
                    at_query_origin=False,
                    candidate_object_ids=("o",),
                    attribution=ATTRIBUTION_UNIQUE,
                ),
            )
        else:
            hits = ()
    return RayQuery(
        query_id=f"q_{x}_{z}",
        purpose=purpose,
        api="world.cast_ray(initial_location, final_location)",
        timestamp_utc=STAMP,
        origin=origin,
        endpoint=endpoint,
        z_m=z,
        floor_z_m=FLOOR_Z,
        hits=hits,
        scope_window=window,
        error=error,
    )


def test_unreal_cm_to_m_uses_explicit_centimetre_conversion():
    assert unreal_cm_to_m(100.0) == pytest.approx(1.0)
    assert unreal_cm_to_m(-125.5) == pytest.approx(-1.255)


def test_world_box_from_local_applies_scale_rotation_and_translation():
    box = world_box_from_local(
        Vec3(0.5, 0.0, 0.0),
        Vec3(1.0, 2.0, 0.5),
        location=Vec3(10.0, 20.0, 5.0),
        rotation=Rotation(yaw_deg=90.0),
        scale=Vec3(2.0, 1.0, 1.0),
    )
    assert box.center.x == pytest.approx(10.0)
    assert box.center.y == pytest.approx(21.0)
    assert box.center.z == pytest.approx(5.0)
    assert box.x_span == pytest.approx((8.0, 12.0))
    assert box.y_span == pytest.approx((19.0, 23.0))
    assert box.z_span == pytest.approx((4.5, 5.5))
    assert len(box.vertices()) == 8


def test_oriented_box_contains_and_z_span_respect_rotation():
    box = OrientedBox(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 1.0, 1.0), Rotation(yaw_deg=45.0))
    assert box.contains(Vec3(0.0, 0.0, 0.9))
    assert not box.contains(Vec3(0.0, 0.0, 1.1))
    assert box.contains(Vec3(0.7, 0.7, 0.0))
    assert not box.contains(Vec3(0.75, 0.75, 0.0))
    assert box.contains(Vec3(0.75, 0.75, 0.0), tolerance=0.1)
    assert box.z_span == pytest.approx((-1.0, 1.0))


def test_vehicle_z_band_matches_measured_bbox_record():
    band = _band()
    assert band.body_bottom_z_m == pytest.approx(5.77850783, abs=1e-8)
    assert band.body_top_z_m == pytest.approx(7.31882155, abs=1e-8)
    assert band.bottom_above_floor_m == pytest.approx(-0.02149217, abs=1e-8)
    assert band.top_above_floor_m == pytest.approx(1.51882155, abs=1e-8)


def test_parse_ray_hits_keeps_missing_label_and_origin_hit():
    obj = _object("col", (0.0, 0.0, 6.5), (0.5, 0.3, 1.4))
    raw_hits = [
        SimpleNamespace(
            location=SimpleNamespace(x=0.0, y=-0.3, z=6.5),
            label=None,
        ),
        SimpleNamespace(
            location=SimpleNamespace(x=0.0, y=0.0, z=6.5),
            label="NONE",
        ),
    ]
    hits = parse_ray_hits(raw_hits, origin=Vec3(0.0, 0.0, 6.5), objects=(obj,))
    assert len(hits) == 2
    assert hits[0].label is None
    assert hits[0].label_repr == "None"
    assert hits[0].candidate_object_ids == ("col",)
    assert hits[0].attribution == ATTRIBUTION_UNIQUE
    assert hits[1].at_query_origin is True


def test_attribute_point_prefers_dominant_box_and_reports_ambiguity():
    tiny = _object("tiny", (0.0, 0.0, 6.0), (0.1, 0.1, 0.1))
    large = _object("large", (0.0, 0.0, 6.0), (2.0, 2.0, 2.0))
    ids, status = attribute_point(Vec3(0.0, 0.0, 6.0), (large, tiny))
    assert status == ATTRIBUTION_UNIQUE_DOMINANT
    assert ids[0] == "tiny"

    first = _object("a", (0.0, 0.0, 6.0), (1.0, 1.0, 1.0))
    second = _object("b", (0.0, 0.0, 6.0), (1.0, 1.0, 1.0))
    ids, status = attribute_point(Vec3(0.0, 0.0, 6.0), (first, second))
    assert status == ATTRIBUTION_AMBIGUOUS
    assert set(ids) == {"a", "b"}


def test_ray_query_scope_window_controls_classification_but_not_raw_hits():
    outside = RayHit(
        location=Vec3(0.0, -9.0, 6.5),
        label=None,
        label_repr="NONE",
        distance_m=0.2,
        at_query_origin=False,
        candidate_object_ids=(),
        attribution=ATTRIBUTION_UNIQUE,
    )
    query = _query(
        0.0,
        hit=False,
        hits=(outside,),
        window=(-11.6, -10.4),
    )
    assert len(query.hits) == 1
    assert query.hit is False
    assert query.classification == CLASS_KNOWN_CLEAR_AT_TESTED_HEIGHT

    inside = RayHit(
        location=Vec3(0.0, -11.0, 6.5),
        label=None,
        label_repr="NONE",
        distance_m=1.8,
        at_query_origin=False,
        candidate_object_ids=("col",),
        attribution=ATTRIBUTION_UNIQUE,
    )
    query = _query(0.0, hit=False, hits=(inside,), window=(-11.6, -10.4))
    assert query.classification == CLASS_KNOWN_OBSTACLE


def test_ray_query_error_is_unknown_not_clear():
    query = _query(0.0, hit=False, error="RuntimeError: boom")
    assert classify_ray_query(query) == CLASS_UNKNOWN


def test_known_obstacle_requires_overlap_and_ray_confirmation():
    band = _band()
    column = _object("col", (-14.45, -11.0, 7.2), (0.56, 0.31, 1.4))
    confirmed = classify_scene_object(column, band, ray_confirmed_ids={"col"})
    assert confirmed.classification == CLASS_KNOWN_OBSTACLE
    assert confirmed.height_relation == RELATION_OVERLAPS_VEHICLE_BODY

    unconfirmed = classify_scene_object(column, band, ray_confirmed_ids=set())
    assert unconfirmed.classification == CLASS_UNKNOWN
    assert unconfirmed.physical_evidence != PHYSICAL_RAY_CONFIRMED


def test_above_vehicle_beam_is_not_known_obstacle_for_the_vehicle_body():
    band = _band()
    beam = _object("beam", (-11.0, -11.0, 8.8), (4.0, 0.33, 0.2))
    result = classify_scene_object(beam, band, ray_confirmed_ids={"beam"})
    assert result.height_relation == RELATION_ABOVE_VEHICLE_BODY
    assert result.classification == CLASS_UNKNOWN
    assert result.physical_evidence == PHYSICAL_RAY_CONFIRMED
    assert result.overlaps_vehicle_body is False


def test_non_volumetric_decal_is_not_a_solid_obstacle():
    band = _band()
    decal = _object("decal", (-11.0, -10.5, 5.801), (0.5, 4.0, 0.0))
    result = classify_scene_object(decal, band, ray_confirmed_ids={"decal"})
    assert result.height_relation == RELATION_NON_VOLUMETRIC
    assert result.classification == CLASS_UNKNOWN
    assert result.physical_evidence == PHYSICAL_NON_VOLUMETRIC
    assert decal.world_box.non_volumetric is True


def test_ground_surface_is_not_a_vehicle_body_obstacle():
    band = _band()
    floor = _object("floor", (-11.0, -8.0, 5.75), (4.0, 2.0, 0.05))
    result = classify_scene_object(
        floor,
        band,
        ray_confirmed_ids={"floor"},
        ground_surface_top_z_m=5.801,
    )
    assert result.height_relation == RELATION_GROUND_SURFACE
    assert result.classification == CLASS_UNKNOWN
    assert result.overlaps_vehicle_body is False
    assert result.physical_evidence == PHYSICAL_GROUND_SURFACE


def test_low_object_above_measured_ground_is_still_an_obstacle():
    band = _band()
    stop = _object("stop", (0.0, 0.0, 5.85), (0.1, 0.3, 0.055))
    result = classify_scene_object(
        stop,
        band,
        ray_confirmed_ids={"stop"},
        ground_surface_top_z_m=5.801,
    )
    assert result.height_relation == RELATION_OVERLAPS_VEHICLE_BODY
    assert result.classification == CLASS_KNOWN_OBSTACLE


def test_edge_y_band_excludes_objects_off_the_edge():
    on_edge = _object("on_edge", (-14.5, -11.0, 7.2), (0.5, 0.3, 1.4))
    off_edge = _object("off_edge", (-8.5, -10.3, 7.2), (0.5, 0.1, 1.4))
    band = _band()
    classifications = {
        obj.object_id: classify_scene_object(
            obj, band, ray_confirmed_ids={"on_edge", "off_edge"}
        )
        for obj in (on_edge, off_edge)
    }
    result = assess_continuous_boundary(
        (on_edge, off_edge),
        classifications,
        x_min_m=-15.0,
        x_max_m=-3.0,
        edge_y_band_m=(-11.4, -10.6),
    )
    assert result["continuous_coverage"] is False
    assert [item["object_id"] for item in result["contributing_objects"]] == [
        "on_edge"
    ]


def test_sampled_runs_do_not_span_untested_gap():
    queries = [
        _query(0.0, hit=True),
        _query(0.1, hit=True),
        _query(0.2, hit=True),
        _query(1.0, hit=False),
        _query(1.1, hit=False),
    ]
    runs = merge_sampled_runs(queries, sample_step_m=0.1)
    assert len(runs) == 2
    hit_run, clear_run = runs
    assert hit_run.classification == CLASS_KNOWN_OBSTACLE
    assert (hit_run.x_min_sampled_m, hit_run.x_max_sampled_m) == (0.0, 0.2)
    assert hit_run.sample_count == 3
    assert clear_run.classification == CLASS_KNOWN_CLEAR_AT_TESTED_HEIGHT
    assert (clear_run.x_min_sampled_m, clear_run.x_max_sampled_m) == (1.0, 1.1)
    assert hit_run.to_metadata()["continuous_claim"] is False
    assert "not interpolated" in hit_run.to_metadata()["note"]


def test_continuous_boundary_reports_large_gap():
    first = _object("col_a", (-14.5, -11.0, 7.2), (0.5, 0.31, 1.4))
    second = _object("col_b", (-7.5, -11.0, 7.2), (0.5, 0.31, 1.4))
    band = _band()
    classifications = {
        obj.object_id: classify_scene_object(
            obj, band, ray_confirmed_ids={"col_a", "col_b"}
        )
        for obj in (first, second)
    }
    result = assess_continuous_boundary(
        (first, second),
        classifications,
        x_min_m=-15.0,
        x_max_m=-3.0,
    )
    assert result["continuous_coverage"] is False
    assert result["gap_x_intervals_m"] == [[-14.0, -8.0], [-7.0, -3.0]]
    assert result["gap_widths_m"] == pytest.approx([6.0, 4.0])


def test_scene_object_cannot_claim_a_collision_flag():
    box = OrientedBox(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 1.0, 1.0))
    with pytest.raises(ValueError):
        SceneObject(
            object_id="x",
            name="x",
            object_type="TEST",
            source_api="test",
            transform_location=box.center,
            transform_rotation=Rotation(),
            transform_scale=None,
            local_box=None,
            world_box=box,
            collision_enabled=True,
            collision_note="invented",
        )


def test_scene_object_metadata_records_unknown_scale_and_collision():
    obj = _object("col", (0.0, 0.0, 7.2), (0.5, 0.3, 1.4))
    metadata = scene_object_to_metadata(obj)
    assert metadata["transform"]["scale"] is None
    assert metadata["collision_enabled"] is None
    assert metadata["local_bounding_box"] is None
    assert metadata["world_bounding_box"]["z_span_m"] == pytest.approx([5.8, 8.6])


def test_merge_sampled_runs_splits_on_height_and_class():
    hit_mid = _query(0.0, hit=True, z=6.55)
    miss_mid = _query(0.1, hit=False, z=6.55)
    hit_high = _query(0.2, hit=True, z=8.8)
    runs = merge_sampled_runs((hit_mid, miss_mid, hit_high), sample_step_m=0.1)
    assert len(runs) == 3
    assert [run.z_m for run in runs] == [6.55, 6.55, 8.8]
    assert not any(math.isnan(run.above_floor_m) for run in runs)
