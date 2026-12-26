#!/usr/bin/env python3
"""CAP-18.03-02-01: scene-derived parking target discovery.

Read-only CARLA runner. It captures one scene snapshot, reconstructs the
production scene geometry, selects candidate clusters from that geometry (no bay
ids or hard-coded coordinates), captures ray-cast occupancy for each cluster,
and runs ``vln.carla.parking_target_discovery.discover_parking_targets``.

No Kernel session, no permit, no ``parking.move``, no vehicle motion, and no
world settings change.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from collections import Counter
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from vln.carla.parking_target_discovery import (
    discover_parking_targets,
    scene_identity_for_model,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.runtime_occupancy import snapshot_from_capture_result
from vln.carla.scene_geometry import (
    CANDIDATE_DISCOVERED,
    CANDIDATE_PARTIAL,
    DiscoveryConfig,
    reconstruct_scene_geometry,
)
from vln.carla.scene_snapshot import collect_scene_snapshot
from vln.carla.target_region_capture import (
    build_target_region_spec,
    capture_target_region,
)

TASK_ID = "CAP-18.03-02-01"
EXIT_OK = 0
EXIT_ERROR = 5
DEFAULT_OUT = REPO_ROOT / "artifacts/cap-18-03-02-01"
OCC_RESOLUTION_M = 0.4
OCC_MARGIN_M = 0.2
OCC_SAMPLE_STEP_M = 0.10
MAX_CAPTURE_CELLS = 6000
GROUND_OFFSET_M = 0.035
BODY_BOTTOM_OFFSET_M = 0.115
BODY_TOP_OFFSET_M = 1.615


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _slug(value: str) -> str:
    return re.sub(r"[^0-9A-Za-z]+", "-", value).strip("-").lower()


def candidate_clusters(
    model: object,
    *,
    roi_size_m: float,
    max_clusters: int,
) -> list[dict]:
    """Group measured candidates into spatial clusters, highest support first."""

    levels = {item.level_id: item for item in model.floor_levels}
    accepted = [
        item
        for item in model.candidates
        if item.status in (CANDIDATE_DISCOVERED, CANDIDATE_PARTIAL)
        and item.level_id in levels
    ]
    if not accepted:
        return []
    level_counts = Counter(item.level_id for item in accepted)
    level_id = max(
        level_counts, key=lambda key: (level_counts[key], key)
    )
    subset = [item for item in accepted if item.level_id == level_id]
    buckets: dict[tuple[int, int], list] = {}
    for item in subset:
        key = (
            int(math.floor(item.center_world_m[0] / roi_size_m)),
            int(math.floor(item.center_world_m[1] / roi_size_m)),
        )
        buckets.setdefault(key, []).append(item)
    ranked = sorted(
        buckets.items(),
        key=lambda pair: (
            -sum(1 for item in pair[1] if item.status == CANDIDATE_DISCOVERED),
            -len(pair[1]),
            pair[0],
        ),
    )
    clusters: list[dict] = []
    for index, (key, items) in enumerate(ranked[:max_clusters]):
        # The ROI follows the measured candidates, padded by the largest
        # candidate envelope so a target footprint is not clipped by the
        # bucket that happened to centre it.
        padding = max(
            max(
                max(item.length_m, item.width_m) / 2.0 + 0.5
                for item in items
            ),
            3.5,
        )
        x_min = min(item.center_world_m[0] for item in items) - padding
        x_max = max(item.center_world_m[0] for item in items) + padding
        y_min = min(item.center_world_m[1] for item in items) - padding
        y_max = max(item.center_world_m[1] for item in items) + padding
        center_x = 0.5 * (x_min + x_max)
        center_y = 0.5 * (y_min + y_max)
        polygon = (
            (x_min, y_min),
            (x_max, y_min),
            (x_max, y_max),
            (x_min, y_max),
        )
        clusters.append(
            {
                "cluster_id": f"cluster-{index + 1:02d}",
                "level_id": level_id,
                "level_z_m": float(levels[level_id].z_m),
                "center_xy_m": [round(center_x, 6), round(center_y, 6)],
                "roi_size_m": [round(x_max - x_min, 6), round(y_max - y_min, 6)],
                "roi_polygon_xy_m": [[round(x, 6), round(y, 6)] for x, y in polygon],
                "candidate_count": len(items),
                "discovered_count": sum(
                    1 for item in items if item.status == CANDIDATE_DISCOVERED
                ),
                "bucket": list(key),
            }
        )
    return clusters


def capture_cluster_occupancy(
    world: object,
    carla_module: object,
    cluster: dict,
    *,
    scene_id: str,
    run_id: str,
    timestamp_utc: str,
) -> object:
    level_z = float(cluster["level_z_m"])
    spec = build_target_region_spec(
        cluster["roi_polygon_xy_m"],
        scene_id=scene_id,
        ground_top_m=level_z + GROUND_OFFSET_M,
        body_bottom_m=level_z + BODY_BOTTOM_OFFSET_M,
        body_top_m=level_z + BODY_TOP_OFFSET_M,
        footprint=PARKING_FOOTPRINT,
        resolution_m=OCC_RESOLUTION_M,
        margin_m=OCC_MARGIN_M,
        sample_step_m=OCC_SAMPLE_STEP_M,
    )
    result = capture_target_region(
        spec,
        world,
        carla_module,
        run_id=run_id,
        timestamp_utc=timestamp_utc,
        max_cells=MAX_CAPTURE_CELLS,
    )
    return result, snapshot_from_capture_result(
        result,
        scene_id=scene_id,
        template=spec.grid_template(),
        source="vln.carla.target_region_capture:cap18_03_02_01",
    )


def subset_model(model: object, cluster: dict) -> object:
    polygon = cluster["roi_polygon_xy_m"]
    x_min = min(point[0] for point in polygon)
    x_max = max(point[0] for point in polygon)
    y_min = min(point[1] for point in polygon)
    y_max = max(point[1] for point in polygon)
    candidates = tuple(
        item
        for item in model.candidates
        if item.level_id == cluster["level_id"]
        and x_min <= item.center_world_m[0] <= x_max
        and y_min <= item.center_world_m[1] <= y_max
    )
    return replace(model, candidates=candidates)


def occupancy_record(capture: object, occupancy: object) -> dict:
    return {
        "schema": "vln.carla.parking_target_discovery.occupancy_capture.v1",
        "scene_id": occupancy.scene_id,
        "run_id": capture.run_id,
        "captured_at_utc": occupancy.captured_at_utc,
        "status_counts": occupancy.counts(),
        "coverage_bounds_m": [round(value, 6) for value in occupancy.coverage_bounds],
        "grid": {
            **occupancy.cells.to_metadata(),
            "statuses": list(occupancy.cells.statuses),
        },
        "views": [view.to_metadata() for view in occupancy.views],
        "merge_notes": list(occupancy.merge_notes),
        "cell_evidence": [
            evidence.to_metadata() for evidence in occupancy.cell_evidence
        ],
        "runtime": dict(capture.runtime),
        "no_ego_exclusion": True,
    }


def aggregate_summary(
    per_cluster: list[dict],
) -> dict:
    best: dict[str, dict] = {}
    for entry in per_cluster:
        for record in entry["inventory"]["records"]:
            target_id = record["target_id"]
            rank = (
                0 if record["target_status"] == "VALID" else 1,
                0 if record["occupancy_status"] == "CLEAR_AT_TESTED_QUERY" else 1,
            )
            existing = best.get(target_id)
            if existing is None or rank < existing["rank"]:
                best[target_id] = {"rank": rank, "record": record}
    records = [item["record"] for item in best.values()]
    target_status = Counter(item["target_status"] for item in records)
    occupancy_status = Counter(item["occupancy_status"] for item in records)
    semantic_status = Counter(item["semantic_status"] for item in records)
    geometric_status = Counter(item["geometric_status"] for item in records)
    evidence_status = Counter(item["evidence_status"] for item in records)
    rejection_counts: Counter = Counter()
    for record in records:
        for reason in record["rejection_reasons"]:
            rejection_counts[reason.split(":", 1)[0]] += 1
    return {
        "clusters_run": len(per_cluster),
        "unique_target_count": len(records),
        "target_status_counts": dict(sorted(target_status.items())),
        "occupancy_status_counts": dict(sorted(occupancy_status.items())),
        "semantic_status_counts": dict(sorted(semantic_status.items())),
        "geometric_status_counts": dict(sorted(geometric_status.items())),
        "evidence_status_counts": dict(sorted(evidence_status.items())),
        "route_feasibility_counts": {"NOT_EVALUATED": len(records)},
        "rejection_reason_counts": dict(sorted(rejection_counts.items())),
        "valid_targets": [
            item
            for item in records
            if item["target_status"] == "VALID"
        ],
        "all_target_ids": [item["target_id"] for item in records],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--roi-size-m", type=float, default=18.0)
    parser.add_argument("--max-clusters", type=int, default=3)
    parser.add_argument("--max-age-s", type=float, default=900.0)
    parser.add_argument("--max-capture-skew-s", type=float, default=900.0)
    parser.add_argument("--max-candidates", type=int, default=400)
    parser.add_argument("--max-floor-levels", type=int, default=2)
    parser.add_argument("--skip-capture", action="store_true")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    started = utc_now()
    summary: dict = {
        "task_id": TASK_ID,
        "started_utc": started,
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "set_transform": False,
            "world_settings_changed": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
            "model_calls": "NONE",
        },
        "status": "STARTED",
        "error": None,
    }
    try:
        import carla  # noqa: E402

        client = carla.Client(args.host, args.port)
        client.set_timeout(30.0)
        world = client.get_world()
        map_name = world.get_map().name
        server_version = client.get_server_version()
        client_version = client.get_client_version()
        summary["carla"] = {
            "endpoint": f"{args.host}:{args.port}",
            "map_name": map_name,
            "server_version": server_version,
            "client_version": client_version,
        }

        snapshot = collect_scene_snapshot(
            world,
            carla,
            static_region_radius_m=None,
            server_version=server_version,
            client_version=client_version,
            endpoint=f"{args.host}:{args.port}",
        )
        write_json(out_dir / "scene_snapshot.json", snapshot.to_metadata())
        summary["snapshot"] = {
            "snapshot_id": snapshot.snapshot_id,
            "timestamp_utc": snapshot.timestamp_utc,
            "collection_status": snapshot.collection_status.to_metadata(),
            "ego_available": snapshot.ego_state.available,
            "actor_count": len(snapshot.actors),
            "static_object_count": len(snapshot.static_obstacles),
        }

        model = reconstruct_scene_geometry(
            snapshot,
            config=DiscoveryConfig(
                max_candidates=args.max_candidates,
                max_floor_levels=args.max_floor_levels,
            ),
            source_snapshot_path=str(out_dir / "scene_snapshot.json"),
        )
        model.save(out_dir / "scene_geometry_model.json")
        identity = scene_identity_for_model(model)
        summary["scene_geometry"] = {
            "model_id": model.model_id,
            "model_status": model.model_status,
            "scene_id": identity.scene_id,
            "floor_levels": [
                {
                    "level_id": item.level_id,
                    "z_m": item.z_m,
                    "bounds_m": list(item.bounds_m),
                }
                for item in model.floor_levels
            ],
            "candidate_count": len(model.candidates),
            "candidate_status_counts": dict(
                sorted(Counter(item.status for item in model.candidates).items())
            ),
        }

        clusters = candidate_clusters(
            model,
            roi_size_m=args.roi_size_m,
            max_clusters=args.max_clusters,
        )
        summary["clusters"] = clusters
        per_cluster: list[dict] = []
        for cluster in clusters:
            cluster_dir = out_dir / "clusters" / cluster["cluster_id"]
            cluster_dir.mkdir(parents=True, exist_ok=True)
            entry: dict = {"cluster": cluster, "status": "STARTED", "error": None}
            try:
                cluster_model = subset_model(model, cluster)
                cluster_capture_id = f"{identity.scene_id}:{_slug(cluster['cluster_id'])}"
                occupancy = None
                if not args.skip_capture:
                    run_id = f"{TASK_ID}-{cluster['cluster_id']}-{snapshot.snapshot_id}"
                    captured_at = utc_now()
                    capture, occupancy = capture_cluster_occupancy(
                        world,
                        carla,
                        cluster,
                        scene_id=identity.scene_id,
                        run_id=run_id,
                        timestamp_utc=captured_at,
                    )
                    write_json(
                        cluster_dir / "occupancy_capture.json",
                        occupancy_record(capture, occupancy),
                    )
                inventory = discover_parking_targets(
                    cluster_model,
                    occupancy=occupancy,
                    footprint=PARKING_FOOTPRINT,
                    now_utc=utc_now(),
                    max_evidence_age_s=args.max_age_s,
                    max_capture_skew_s=args.max_capture_skew_s,
                )
                payload = inventory.to_metadata()
                payload["cluster_capture_id"] = cluster_capture_id
                payload["cluster"] = cluster
                write_json(cluster_dir / "targets.json", payload)
                entry.update(
                    {
                        "status": "COMPLETE",
                        "inventory": payload,
                        "target_count": len(payload["records"]),
                        "target_status_counts": payload["summary"][
                            "target_status_counts"
                        ],
                        "occupancy_status_counts": payload["summary"][
                            "occupancy_status_counts"
                        ],
                    }
                )
            except Exception as error:  # recorded, never disguised
                entry.update({"status": "FAILED", "error": f"{type(error).__name__}: {error}"})
            per_cluster.append(entry)

        summary["per_cluster"] = per_cluster
        summary["aggregate"] = aggregate_summary(
            [item for item in per_cluster if item.get("inventory")]
        )
        summary["status"] = "COMPLETE"
        summary["finished_utc"] = utc_now()
        write_json(out_dir / "summary.json", summary)
        _write_report(out_dir, summary)
        return EXIT_OK
    except Exception as error:
        summary["status"] = "FAILED"
        summary["error"] = f"{type(error).__name__}: {error}"
        summary["finished_utc"] = utc_now()
        write_json(out_dir / "summary.json", summary)
        return EXIT_ERROR


def _write_report(out_dir: Path, summary: dict) -> None:
    lines = [
        f"# {TASK_ID} — Scene-derived Parking Target Discovery",
        "",
        f"- status: `{summary.get('status')}`",
        f"- map: `{summary.get('carla', {}).get('map_name')}`",
        f"- snapshot: `{summary.get('snapshot', {}).get('snapshot_id')}`",
        f"- scene: `{summary.get('scene_geometry', {}).get('scene_id')}`",
        f"- candidates: {summary.get('scene_geometry', {}).get('candidate_count')}",
        "",
        "## Safety",
        "",
        "No Kernel session, permit, `parking.move`, vehicle motion, world setting",
        "change or model call was performed.",
        "",
    ]
    aggregate = summary.get("aggregate") or {}
    if aggregate:
        lines.extend(
            [
                "## Aggregate",
                "",
                f"- clusters: {aggregate.get('clusters_run')}",
                f"- unique targets: {aggregate.get('unique_target_count')}",
                f"- target status: `{aggregate.get('target_status_counts')}`",
                f"- occupancy status: `{aggregate.get('occupancy_status_counts')}`",
                f"- semantic status: `{aggregate.get('semantic_status_counts')}`",
                f"- geometric status: `{aggregate.get('geometric_status_counts')}`",
                f"- evidence status: `{aggregate.get('evidence_status_counts')}`",
                f"- route feasibility: `{aggregate.get('route_feasibility_counts')}`",
                "",
                "## Valid targets",
                "",
            ]
        )
        for record in aggregate.get("valid_targets", []):
            geometry = record["geometry"]
            lines.append(
                "| {target} | {candidate} | ({x:.2f}, {y:.2f}) | {heading:.1f}° | "
                "{length:.2f}×{width:.2f} m | occupancy `{occupancy}` |".format(
                    target=record["target_id"],
                    candidate=record["source_candidate_id"],
                    x=geometry["center_xy_m"][0],
                    y=geometry["center_xy_m"][1],
                    heading=geometry["heading_deg"],
                    length=geometry["length_m"],
                    width=geometry["width_m"],
                    occupancy=record["occupancy_status"],
                )
            )
        if not aggregate.get("valid_targets"):
            lines.append("No target passed semantic + geometric + evidence validity.")
        lines.append("")
    (out_dir / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())