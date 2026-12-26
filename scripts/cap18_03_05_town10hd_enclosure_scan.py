#!/usr/bin/env python3
"""CAP-18.03-05: geometry-only scan for physically enclosed parking bays.

Town10HD_Opt has no OpenDRIVE parking lanes and few measurable parking
markings, so the marking-driven production detector is not sufficient. This
script scans the captured static-object snapshot for free rectangles of
parking-bay size that are physically bounded on three sides and open on the
fourth, then verifies the best candidates with the production
``verify_boundary_support`` ray gate.

Read-only: no ego, no sensor, no motion, no Kernel session.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import numpy as np

_VEGETATION = (
    "foliage",
    "tree",
    "bush",
    "grass",
    "plant",
    "hedge",
    "flower",
)
_VEHICLE = (
    "parked",
    "vehicle",
    "car",
    "truck",
    "bus",
    "motorcycle",
    "bicycle",
    "vespa",
    "pedestrian",
    "rider",
)
_GROUND = (
    "plane",
    "ground",
    "terrain",
    "road",
    "sidewalk",
    "water",
    "landscape",
)


def _body_span_ok(obj):
    box = obj.get("world_bounding_box") or {}
    center = box.get("center_m") or [0, 0, 0]
    half = box.get("half_extent_m") or [0, 0, 0]
    if half[0] > 60.0 or half[1] > 60.0:
        return False
    return center[2] + half[2] > 0.20 and center[2] - half[2] < 1.80


def _is_obstacle(obj):
    name = str(obj.get("name") or "").lower()
    if any(token in name for token in _GROUND + _VEGETATION):
        return False
    return _body_span_ok(obj)


def _is_wall(obj):
    name = str(obj.get("name") or "").lower()
    if any(token in name for token in _VEGETATION + _VEHICLE + _GROUND):
        return False
    box = obj.get("world_bounding_box") or {}
    half = box.get("half_extent_m") or [0, 0, 0]
    if half[0] <= 0.02 and half[1] <= 0.02:
        return False
    return _body_span_ok(obj)


def _spans(obj):
    box = obj.get("world_bounding_box") or {}
    xs = box.get("x_span_m")
    ys = box.get("y_span_m")
    if not xs or not ys:
        return None
    return float(xs[0]), float(xs[1]), float(ys[0]), float(ys[1])


class Grid:
    def __init__(self, x0, y0, nx, ny, step):
        self.x0 = x0
        self.y0 = y0
        self.nx = nx
        self.ny = ny
        self.step = step
        self.data = np.zeros((nx, ny), dtype=bool)

    def fill(self, obj):
        spans = _spans(obj)
        if spans is None:
            return
        x0, x1, y0, y1 = spans
        i0 = max(0, int(math.floor((x0 - self.x0) / self.step)))
        i1 = min(self.nx - 1, int(math.ceil((x1 - self.x0) / self.step)))
        j0 = max(0, int(math.floor((y0 - self.y0) / self.step)))
        j1 = min(self.ny - 1, int(math.ceil((y1 - self.y0) / self.step)))
        if i1 >= i0 and j1 >= j0:
            self.data[i0 : i1 + 1, j0 : j1 + 1] = True

    def fill_obb(self, obj):
        box = obj.get("world_bounding_box") or {}
        center = box.get("center_m") or [0, 0, 0]
        half = box.get("half_extent_m") or [0, 0, 0]
        rotation = box.get("rotation_deg") or [0, 0, 0]
        if half[0] > 25.0 or half[1] > 25.0:
            self.fill(obj)
            return
        yaw = math.radians(float(rotation[1]))
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        local = (
            (-half[0], -half[1]),
            (half[0], -half[1]),
            (half[0], half[1]),
            (-half[0], half[1]),
        )
        corners = [
            (
                float(center[0]) + cos_y * px - sin_y * py,
                float(center[1]) + sin_y * px + cos_y * py,
            )
            for px, py in local
        ]
        xs = [point[0] for point in corners]
        ys = [point[1] for point in corners]
        i0 = max(0, int(math.floor((min(xs) - self.x0) / self.step)))
        i1 = min(self.nx - 1, int(math.ceil((max(xs) - self.x0) / self.step)))
        j0 = max(0, int(math.floor((min(ys) - self.y0) / self.step)))
        j1 = min(self.ny - 1, int(math.ceil((max(ys) - self.y0) / self.step)))
        if i1 < i0 or j1 < j0:
            return
        from matplotlib.path import Path

        polygon = Path(corners)
        ii, jj = np.meshgrid(
            np.arange(i0, i1 + 1), np.arange(j0, j1 + 1), indexing="ij"
        )
        points = np.column_stack(
            (
                self.x0 + ii.ravel() * self.step,
                self.y0 + jj.ravel() * self.step,
            )
        )
        inside = polygon.contains_points(points)
        self.data[ii.ravel()[inside], jj.ravel()[inside]] = True

    def integral(self):
        return np.pad(
            self.data.cumsum(0).cumsum(1), ((1, 0), (1, 0)), mode="constant"
        )

    def count(self, integral, i0, i1, j0, j1):
        i0 = np.clip(i0, 0, self.nx)
        i1 = np.clip(i1, 0, self.nx)
        j0 = np.clip(j0, 0, self.ny)
        j1 = np.clip(j1, 0, self.ny)
        return (
            integral[i1, j1]
            - integral[i0, j1]
            - integral[i1, j0]
            + integral[i0, j0]
        )


def _scan_orientation(
    occupied,
    walls,
    *,
    width_m,
    depth_m,
    band_m,
    entry_depth_m,
    long_axis="y",
    min_side_fraction=0.85,
    max_entry_fraction=0.15,
):
    """Return candidate centers for axis-aligned bays.

    ``long_axis='y'`` places the bay depth along y and tests the front/back
    entries; ``long_axis='x'`` places the depth along x and tests left/right.
    """

    step = occupied.step
    nx, ny = occupied.nx, occupied.ny
    if long_axis == "x":
        width_m, depth_m = depth_m, width_m
    half_w = max(1, int(round(width_m / step / 2)))
    half_d = max(1, int(round(depth_m / step / 2)))
    band = max(1, int(round(band_m / step)))
    entry_depth = max(1, int(round(entry_depth_m / step)))

    I_occ = occupied.integral()
    I_wall = walls.integral()

    i = np.arange(half_w, nx - half_w - band)
    j = np.arange(half_d, ny - half_d - band - entry_depth)
    if i.size == 0 or j.size == 0:
        return []
    I, J = np.meshgrid(i, j, indexing="ij")

    def rect(integral, ii0, ii1, jj0, jj1):
        ii0 = np.clip(ii0, 0, nx)
        ii1 = np.clip(ii1, 0, nx)
        jj0 = np.clip(jj0, 0, ny)
        jj1 = np.clip(jj1, 0, ny)
        return (
            integral[ii1, jj1]
            - integral[ii0, jj1]
            - integral[ii1, jj0]
            + integral[ii0, jj0]
        )

    interior = rect(
        I_occ, I - half_w, I + half_w, J - half_d, J + half_d
    )
    # Bands just outside each side.
    left = rect(
        I_wall, I - half_w - band, I - half_w, J - half_d, J + half_d
    )
    right = rect(
        I_wall, I + half_w, I + half_w + band, J - half_d, J + half_d
    )
    front = rect(
        I_wall, I - half_w, I + half_w, J - half_d - band, J - half_d
    )
    back = rect(
        I_wall, I - half_w, I + half_w, J + half_d, J + half_d + band
    )
    corridor_front = rect(
        I_occ,
        I - half_w,
        I + half_w,
        J - half_d - entry_depth,
        J - half_d,
    )
    corridor_back = rect(
        I_occ,
        I - half_w,
        I + half_w,
        J + half_d,
        J + half_d + entry_depth,
    )
    corridor_left = rect(
        I_occ,
        I - half_w - entry_depth,
        I - half_w,
        J - half_d,
        J + half_d,
    )
    corridor_right = rect(
        I_occ,
        I + half_w,
        I + half_w + entry_depth,
        J - half_d,
        J + half_d,
    )

    side_area_y = max(1, (2 * half_d + 1) * band)
    side_area_x = max(1, (2 * half_w + 1) * band)
    fractions = {
        "left": left / side_area_y,
        "right": right / side_area_y,
        "front": front / side_area_x,
        "back": back / side_area_x,
    }
    corridors = {
        "front": corridor_front,
        "back": corridor_back,
        "left": corridor_left,
        "right": corridor_right,
    }
    entry_sides = ("front", "back") if long_axis == "y" else ("left", "right")
    headings = {"front": 90.0, "back": 270.0, "left": 0.0, "right": 180.0}
    found = []
    for entry_side in entry_sides:
        other_sides = [s for s in ("left", "right", "front", "back") if s != entry_side]
        mask = (interior == 0) & (corridors[entry_side] == 0)
        for side in other_sides:
            mask = mask & (fractions[side] >= min_side_fraction)
        mask = mask & (fractions[entry_side] <= max_entry_fraction)
        if not mask.any():
            continue
        score = sum(fractions[s] for s in other_sides) - fractions[entry_side]
        idx = np.flatnonzero(mask.ravel())
        order = np.argsort(-score.ravel()[idx])[:20]
        for k in idx[order]:
            ii, jj = np.unravel_index(k, I.shape)
            found.append(
                {
                    "x": float(occupied.x0 + I[ii, jj] * step),
                    "y": float(occupied.y0 + J[ii, jj] * step),
                    "width_m": width_m if long_axis == "y" else depth_m,
                    "depth_m": depth_m if long_axis == "y" else width_m,
                    "heading_deg": headings[entry_side],
                    "entry_side": entry_side,
                    "score": float(score[ii, jj]),
                    "side_fractions": {
                        **{s: float(fractions[s][ii, jj]) for s in fractions},
                        "entry": float(fractions[entry_side][ii, jj]),
                    },
                }
            )
    return found


def _dedupe(candidates, spacing_m=2.0):
    kept = []
    for candidate in sorted(candidates, key=lambda item: -item["score"]):
        if all(
            math.hypot(
                candidate["x"] - other["x"], candidate["y"] - other["y"]
            )
            >= spacing_m
            for other in kept
        ):
            kept.append(candidate)
    return kept


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--snapshot",
        default=str(
            REPO_ROOT
            / "artifacts/cap-18-03-05/town10hd/scene_snapshot.json"
        ),
    )
    parser.add_argument(
        "--out",
        default=str(
            REPO_ROOT
            / "artifacts/cap-18-03-05/town10hd/enclosure_scan.json"
        ),
    )
    parser.add_argument("--step-m", type=float, default=0.5)
    parser.add_argument("--band-m", type=float, default=0.6)
    parser.add_argument("--entry-depth-m", type=float, default=4.0)
    parser.add_argument("--max-ray-verify", type=int, default=20)
    parser.add_argument("--min-side-fraction", type=float, default=0.85)
    parser.add_argument("--max-entry-fraction", type=float, default=0.15)
    parser.add_argument("--obb", action="store_true")
    parser.add_argument(
        "--region",
        nargs=4,
        type=float,
        metavar=("X0", "X1", "Y0", "Y1"),
        default=None,
    )
    args = parser.parse_args(argv)

    snapshot = json.loads(Path(args.snapshot).read_text(encoding="utf-8"))
    objects = snapshot["static_obstacles"]
    walls = [obj for obj in objects if _is_wall(obj)]
    print("objects", len(objects), "wall-like", len(walls))

    if args.region:
        x0, x1, y0, y1 = args.region
    else:
        spans = [span for span in (_spans(obj) for obj in walls) if span]
        if not spans:
            raise SystemExit("no wall-like objects")
        x0 = min(span[0] for span in spans) - 5.0
        x1 = max(span[1] for span in spans) + 5.0
        y0 = min(span[2] for span in spans) - 5.0
        y1 = max(span[3] for span in spans) + 5.0
    nx = int(math.ceil((x1 - x0) / args.step_m)) + 1
    ny = int(math.ceil((y1 - y0) / args.step_m)) + 1
    print("grid", nx, ny, "bounds", x0, x1, y0, y1)

    def in_region(obj):
        span = _spans(obj)
        if span is None:
            return False
        return not (
            span[1] < x0 or span[0] > x1 or span[3] < y0 or span[2] > y1
        )

    objects = [obj for obj in objects if in_region(obj)]
    walls = [obj for obj in walls if in_region(obj)]
    occupied = Grid(x0, y0, nx, ny, args.step_m)
    wall_grid = Grid(x0, y0, nx, ny, args.step_m)
    obstacles = [obj for obj in objects if _is_obstacle(obj)]
    fill = Grid.fill_obb if args.obb else Grid.fill
    for obj in obstacles:
        fill(occupied, obj)
    for obj in walls:
        fill(wall_grid, obj)
    print("obstacles", len(obstacles))

    candidates = []
    for width_m, depth_m in ((2.6, 5.4), (2.8, 5.8), (2.4, 5.0)):
        for long_axis in ("y", "x"):
            candidates.extend(
                _scan_orientation(
                    occupied,
                    wall_grid,
                    width_m=width_m,
                    depth_m=depth_m,
                    band_m=args.band_m,
                    entry_depth_m=args.entry_depth_m,
                    long_axis=long_axis,
                    min_side_fraction=args.min_side_fraction,
                    max_entry_fraction=args.max_entry_fraction,
                )
            )
    candidates = _dedupe(candidates)
    print("candidates", len(candidates))

    payload = {
        "task_id": "CAP-18.03-05-02",
        "schema": "vln.cap18_03_05.enclosure_scan.v1",
        "snapshot_id": snapshot.get("snapshot_id"),
        "map_name": (snapshot.get("world_identity") or {}).get("map_name"),
        "grid": {
            "step_m": args.step_m,
            "band_m": args.band_m,
            "entry_depth_m": args.entry_depth_m,
            "min_side_fraction": args.min_side_fraction,
            "max_entry_fraction": args.max_entry_fraction,
            "nx": nx,
            "ny": ny,
        },
        "wall_like_object_count": len(walls),
        "candidate_count": len(candidates),
        "candidates": candidates,
        "safety": {
            "vehicle_spawn": "NONE",
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=1) + "\n", encoding="utf-8")
    for candidate in candidates[:args.max_ray_verify]:
        print(
            "candidate",
            round(candidate["x"], 2),
            round(candidate["y"], 2),
            candidate["width_m"],
            candidate["depth_m"],
            candidate["entry_side"],
            round(candidate["score"], 3),
            candidate["side_fractions"],
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())