"""Offline tests for the production ground-plane occupancy region."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest
from PIL import Image

from vln.carla.ground_plane_region import (
    GroundPlaneRegion,
    clip_polygon_to_frame,
    project_ground_plane_region,
    write_ground_plane_model_overlay,
)
from vln.carla.occlusion_geometry import convex_hull
from vln.carla.parking_entities import CameraPose, bay_entity, polygon_area
from vln.vlm.verification_prompt import build_target_verification_prompt

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL03 = (
    REPO_ROOT
    / "docs/evidence/vln-avp-cap-12-03-05-03a-gate-a-real-03"
    / "target_verification/attempt_02"
)
PRODUCTION_SCRIPT = REPO_ROOT / "scripts/carla_cap08c01_session_parking.py"


def _pose(x=0.0, y=0.0, z=10.0, yaw=0.0, pitch=-90.0):
    return CameraPose(x=x, y=y, z=z, yaw_deg=yaw, pitch_deg=pitch, roll_deg=0.0)


def _rectangle() -> list[tuple[float, float]]:
    return [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]


def test_real03_projection_matches_recorded_corners_and_target_floor() -> None:
    record = json.loads(
        (REAL03 / "attempt02_01_recovery_485.json").read_text(encoding="utf-8")
    )
    camera = record["camera"]["world_transform"]
    pose = CameraPose(
        x=camera["x"],
        y=camera["y"],
        z=camera["z"],
        yaw_deg=camera["yaw"],
        pitch_deg=camera["pitch"],
        roll_deg=camera["roll"],
    )
    region = project_ground_plane_region(
        bay_entity("bay11").polygon,
        pose,
        fov_deg=record["camera"]["fov"],
        width=record["camera"]["width"],
        height=record["camera"]["height"],
        floor_z=record["occlusion"]["floor_z"],
    )
    assert region.valid
    assert region.all_vertices_in_frame
    assert not region.clipped
    recorded = record["projection"]["corners"]
    error = max(
        max(abs(a - b) for a, b in zip(ours, theirs))
        for ours, theirs in zip(region.projected_corners, recorded)
    )
    assert error < 0.01
    # The new polygon is exactly the floor polygon projection, not the
    # critical-hull expansion.
    assert polygon_area(list(region.polygon)) == pytest.approx(
        polygon_area([tuple(point) for point in recorded]), rel=1e-4
    )
    critical_area = polygon_area(
        [tuple(point) for point in record["occlusion"]["regions"]["critical"]["image_hull"]]
    )
    assert critical_area > region.area_px * 1.05


def test_camera_world_coordinate_transform() -> None:
    # Camera at z=10 looking down at a floor at z=5. A world polygon centred
    # under the camera must project around the image centre.
    region = project_ground_plane_region(
        _rectangle(),
        _pose(z=10.0),
        fov_deg=90.0,
        width=640,
        height=480,
        floor_z=5.0,
    )
    assert region.valid
    us = [point[0] for point in region.projected_corners]
    vs = [point[1] for point in region.projected_corners]
    assert abs((min(us) + max(us)) / 2.0 - 320.0) < 1e-6
    assert abs((min(vs) + max(vs)) / 2.0 - 240.0) < 1e-6


def test_frame_clipping_keeps_valid_polygon() -> None:
    clipped = clip_polygon_to_frame(
        [(-100.0, -100.0), (740.0, -100.0), (740.0, 580.0), (-100.0, 580.0)],
        width=640,
        height=480,
    )
    assert len(clipped) >= 3
    assert all(
        -1e-6 <= u <= 640.0 + 1e-6 and -1e-6 <= v <= 480.0 + 1e-6
        for u, v in clipped
    )
    assert polygon_area(clipped) > 0.0


def test_partial_vertex_behind_camera_fails_closed() -> None:
    # Camera at origin looking +x; one corner is behind the camera.
    region = project_ground_plane_region(
        [(-2.0, -1.0), (2.0, -1.0), (2.0, 1.0), (-2.0, 1.0)],
        CameraPose(x=0, y=0, z=5, yaw_deg=0, pitch_deg=0, roll_deg=0),
        fov_deg=90,
        width=640,
        height=480,
        floor_z=5,
    )
    assert not region.valid
    assert region.reason == "vertex_behind_camera"


def test_all_vertices_outside_frame_fails_closed() -> None:
    region = project_ground_plane_region(
        [(1000.0, -1.0), (1002.0, -1.0), (1002.0, 1.0), (1000.0, 1.0)],
        _pose(z=10.0),
        fov_deg=90,
        width=640,
        height=480,
        floor_z=9.0,
    )
    assert not region.valid
    assert region.reason in ("outside_frame", "degenerate_region")


def test_invalid_camera_or_polygon_inputs() -> None:
    assert project_ground_plane_region(
        _rectangle(), _pose(), fov_deg=0, width=640, height=480, floor_z=9
    ).reason == "invalid_fov"
    assert project_ground_plane_region(
        _rectangle(), _pose(), fov_deg=90, width=0, height=480, floor_z=9
    ).reason == "invalid_image_size"
    assert project_ground_plane_region(
        _rectangle(), _pose(), fov_deg=90, width=640, height=480, floor_z=math.nan
    ).reason == "invalid_floor_z"
    assert project_ground_plane_region(
        [(0.0, 0.0), (1.0, 1.0)],
        _pose(), fov_deg=90, width=640, height=480, floor_z=9,
    ).reason == "invalid_polygon"


def test_degenerate_area_fails_closed() -> None:
    region = project_ground_plane_region(
        _rectangle(), _pose(), fov_deg=90, width=640, height=480, floor_z=9,
        min_area_px=1e9,
    )
    assert not region.valid
    assert region.reason == "degenerate_region"


def test_vertex_order_is_preserved() -> None:
    region = project_ground_plane_region(
        _rectangle(), _pose(z=10.0), fov_deg=90, width=640, height=480, floor_z=5.0
    )
    assert region.valid
    assert not region.clipped
    assert region.polygon == region.projected_corners


def test_nonconvex_polygon_is_not_convex_hulled() -> None:
    # L-shaped ground polygon; a convex hull would have 4 vertices and a larger
    # area. The production function must preserve the six input vertices/order.
    shape = [(-2.0, -2.0), (2.0, -2.0), (2.0, 0.0), (0.0, 0.0), (0.0, 2.0), (-2.0, 2.0)]
    region = project_ground_plane_region(
        shape, _pose(z=10.0), fov_deg=90, width=640, height=480, floor_z=5.0
    )
    assert region.valid
    assert len(region.polygon) == 6
    assert region.area_px < polygon_area(convex_hull(region.polygon)) - 1.0


def test_invalid_region_does_not_write_overlay(tmp_path: Path) -> None:
    region = GroundPlaneRegion(
        valid=False,
        reason="outside_frame",
        polygon=(),
        projected_corners=(),
        depths=(),
        all_vertices_in_frame=False,
        clipped=False,
        area_px=0.0,
        in_frame_ratio=0.0,
        width=64,
        height=64,
        floor_z=5.0,
    )
    target = tmp_path / "should_not_exist.png"
    path, sha = write_ground_plane_model_overlay(
        bytes(64 * 64 * 3), 64, 64, region, [], "A", target
    )
    assert path is None and sha is None
    assert not target.exists()


def test_overlay_only_marks_ground_region(tmp_path: Path) -> None:
    region = GroundPlaneRegion(
        valid=True,
        reason=None,
        polygon=((10.0, 10.0), (30.0, 10.0), (30.0, 30.0), (10.0, 30.0)),
        projected_corners=((10.0, 10.0), (30.0, 10.0), (30.0, 30.0), (10.0, 30.0)),
        depths=(1.0, 1.0, 1.0, 1.0),
        all_vertices_in_frame=True,
        clipped=False,
        area_px=400.0,
        in_frame_ratio=1.0,
        width=64,
        height=64,
        floor_z=5.0,
    )
    target = tmp_path / "overlay.png"
    path, sha = write_ground_plane_model_overlay(
        bytes(64 * 64 * 3), 64, 64, region, [], "A", target
    )
    assert path is not None and sha
    image = Image.open(target).convert("RGB")
    inside_blue = max(
        image.getpixel((x, y))[2]
        for x in range(11, 30)
        for y in range(11, 30)
    )
    assert inside_blue > 0
    assert image.getpixel((60, 60)) == (0, 0, 0)


def test_production_overlay_call_chain_uses_ground_plane_not_critical_hull() -> None:
    source = PRODUCTION_SCRIPT.read_text(encoding="utf-8")
    assert "write_ground_plane_model_overlay" in source
    assert "project_ground_plane_region" in source
    assert "_visible_target_hull" not in source
    # REGION_CRITICAL may still be used for image-quality metadata, but must
    # not be the target region passed to the model overlay.
    assert "ground_region" in source


def test_verification_prompt_uses_ground_region_language() -> None:
    prompt = build_target_verification_prompt("A")
    assert "地面范围" in prompt
    assert "高亮区域" not in prompt
    assert "A:" in prompt and "Selected:" in prompt


def test_real03_new_region_is_floor_polygon_and_actor_overlap_is_not_hull_expansion() -> None:
    record = json.loads(
        (REAL03 / "attempt02_02_coverage_194.json").read_text(encoding="utf-8")
    )
    camera = record["camera"]["world_transform"]
    pose = CameraPose(
        x=camera["x"], y=camera["y"], z=camera["z"],
        yaw_deg=camera["yaw"], pitch_deg=camera["pitch"], roll_deg=camera["roll"],
    )
    region = project_ground_plane_region(
        bay_entity("bay11").polygon, pose,
        fov_deg=record["camera"]["fov"],
        width=record["camera"]["width"], height=record["camera"]["height"],
        floor_z=record["occlusion"]["floor_z"],
    )
    assert region.valid
    target = [tuple(point) for point in record["projection"]["corners"]]
    # New overlay is the target floor polygon; it is not expected to be a
    # convex hull of cross-height samples.
    assert region.all_vertices_in_frame
    assert len(region.polygon) == len(target)
    old = [tuple(point) for point in record["occlusion"]["regions"]["critical"]["image_hull"]]
    assert polygon_area(old) > polygon_area(target) * 1.05
