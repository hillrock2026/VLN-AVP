#!/usr/bin/env python3
"""Offline REAL-03 ground-plane overlay regression (no CARLA, no model)."""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from PIL import Image  # noqa: E402

from vln.carla.ground_plane_region import (  # noqa: E402
    project_ground_plane_region,
    write_ground_plane_model_overlay,
)
from vln.carla.parking_entities import (  # noqa: E402
    CameraPose,
    bay_entity,
    polygon_area,
    polygon_intersection_area,
)

OLD_ROOT = (
    REPO_ROOT
    / "docs/evidence/vln-avp-cap-12-03-05-03a-gate-a-real-03"
    / "target_verification/attempt_02"
)
OUTPUT = REPO_ROOT / "docs/evidence/vln-avp-cap-12-03-05-04-01-real-03"
FRAMES = (
    ("recovery_485", "attempt02_01_recovery_485.json", 103896592),
    ("coverage_194", "attempt02_02_coverage_194.json", 103896617),
    ("coverage_228", "attempt02_03_coverage_228.json", 103896642),
)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default=str(OUTPUT))
    args = parser.parse_args(argv)
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    entity = bay_entity("bay11")
    results = []
    for view, filename, frame_id in FRAMES:
        record_path = OLD_ROOT / filename
        record = json.loads(record_path.read_text(encoding="utf-8"))
        if int(record["frame_id"]) != frame_id:
            raise RuntimeError(f"frame mismatch for {filename}")
        camera = record["camera"]["world_transform"]
        pose = CameraPose(
            x=float(camera["x"]),
            y=float(camera["y"]),
            z=float(camera["z"]),
            yaw_deg=float(camera["yaw"]),
            pitch_deg=float(camera["pitch"]),
            roll_deg=float(camera["roll"]),
        )
        floor_z = float(record["occlusion"]["floor_z"])
        region = project_ground_plane_region(
            entity.polygon,
            pose,
            fov_deg=float(record["camera"]["fov"]),
            width=int(record["camera"]["width"]),
            height=int(record["camera"]["height"]),
            floor_z=floor_z,
        )
        if not region.valid:
            raise RuntimeError(f"{view}: region invalid: {region.reason}")
        recorded = [tuple(point) for point in record["projection"]["corners"]]
        projection_error = max(
            max(abs(a - b) for a, b in zip(ours, theirs))
            for ours, theirs in zip(region.projected_corners, recorded)
        )
        target_polygon = [tuple(point) for point in recorded]
        target_area = polygon_area(target_polygon)
        old_hull = [
            tuple(point)
            for point in record["occlusion"]["regions"]["critical"]["image_hull"]
        ]
        old_area = polygon_area(old_hull)
        old_overlap = polygon_intersection_area(old_hull, target_polygon)
        old_outside = (old_area - old_overlap) / old_area if old_area else 0.0
        old_coverage = old_overlap / target_area if target_area else 0.0
        new_overlap = polygon_intersection_area(list(region.polygon), target_polygon)
        new_outside = (
            (polygon_area(list(region.polygon)) - new_overlap)
            / polygon_area(list(region.polygon))
            if polygon_area(list(region.polygon))
            else 0.0
        )
        bay03_actor_overlap = 0.0
        for hull in record.get("occluder_hulls", []):
            if not str(hull.get("role_name", "")).startswith("vln_cap07a_parked"):
                continue
            actor_hull = [tuple(point) for point in hull.get("hull") or []]
            if len(actor_hull) < 3:
                continue
            bay03_actor_overlap = max(
                bay03_actor_overlap,
                polygon_intersection_area(list(region.polygon), actor_hull)
                / polygon_area(list(region.polygon)),
            )
        raw_path = REPO_ROOT / record["raw_image"]
        image = Image.open(raw_path).convert("RGB")
        new_path = output / f"new_overlay_{view}_{frame_id}.png"
        new_overlay, new_sha = write_ground_plane_model_overlay(
            image.tobytes(),
            image.width,
            image.height,
            region,
            record.get("occluder_hulls", []),
            "A",
            new_path,
        )
        if new_overlay is None:
            raise RuntimeError(f"{view}: overlay not written")
        old_overlay_path = REPO_ROOT / record["overlay_image"]
        results.append(
            {
                "view": view,
                "frame_id": frame_id,
                "source_record": str(record_path.relative_to(REPO_ROOT)),
                "raw_image": record["raw_image"],
                "old_overlay": record["overlay_image"],
                "old_overlay_sha256": record["overlay_image_sha256"],
                "new_overlay": str(new_path.relative_to(REPO_ROOT)),
                "new_overlay_sha256": new_sha,
                "projection_max_error_px": round(projection_error, 6),
                "region_valid": region.valid,
                "region_all_vertices_in_frame": region.all_vertices_in_frame,
                "region_clipped": region.clipped,
                "region_area_px": round(region.area_px, 3),
                "region_in_frame_ratio": round(region.in_frame_ratio, 6),
                "new_region_outside_target_ratio": round(new_outside, 6),
                "new_region_overlaps_adjacent_actor_ratio": round(
                    bay03_actor_overlap, 6
                ),
                "old_critical_hull": {
                    "area_px": round(old_area, 3),
                    "outside_target_ratio": round(old_outside, 6),
                    "target_coverage_ratio": round(old_coverage, 6),
                    "target_floor_area_px": round(target_area, 3),
                },
                "new_overlay_replaces_critical_hull": True,
                "old_overlay_unchanged": sha256(old_overlay_path)
                == record["overlay_image_sha256"],
                "region_metadata": region.metadata(),
            }
        )
    summary = {
        "schema": "vln.cap1203050401.ground_plane_regression.v1",
        "episode": "cap12-03-05-03a-gate-a-r3",
        "target_bay": "bay11",
        "ground_polygon_world": [list(point) for point in entity.polygon],
        "frames": results,
        "checks": {
            "all_projection_errors_below_0_01_px": all(
                item["projection_max_error_px"] < 0.01 for item in results
            ),
            "all_regions_valid": all(item["region_valid"] for item in results),
            "all_old_overlays_unchanged": all(
                item["old_overlay_unchanged"] for item in results
            ),
            "old_critical_hull_expanded_outside_target": all(
                item["old_critical_hull"]["outside_target_ratio"] > 0.4
                for item in results
            ),
            "new_region_is_target_floor_polygon": all(
                item["new_region_outside_target_ratio"] < 1e-3 for item in results
            ),
        },
    }
    (output / "regression.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if all(summary["checks"].values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
