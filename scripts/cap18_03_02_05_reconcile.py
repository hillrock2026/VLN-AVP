#!/usr/bin/env python3
"""CAP-18.03-02-05: audit the scene-semantic occupancy reconciliation.

Read-only.  Loads the archived 02-04 occupancy grid and scene model, re-runs
the production real-ray probe for the x~-13.07 anomaly cells, reconciles the
grid with the scene semantics and writes:

* ``occupancy_reconciliation.json`` -- per-cell decisions and provenance;
* ``anomaly_probe_hits.json``        -- the real vertical ray hits;
* ``occupancy_reconciled.json``      -- only when a cell actually changed.

No vehicle motion, no spawn, no Kernel session, no permit.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from vln.carla.occupancy_geometry_reconciliation import (  # noqa: E402
    BodyVerticalModel,
    reconcile_scene_occupancy,
)
from vln.carla.scene_adaptive_planning import OccupancyEvidence  # noqa: E402
from vln.carla.scene_geometry import load_scene_geometry  # noqa: E402

TASK_ID = "CAP-18.03-02-05"
SOURCE_DIR = REPO_ROOT / "artifacts/cap-18-03-02-02"
MODEL_PATH = REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_geometry_model.json"
CAPTURE_PATH = REPO_ROOT / "artifacts/cap-18-03-02-05/baseline_capture.json"
OUT_DIR = REPO_ROOT / "artifacts/cap-18-03-02-05"
ANOMALY_X = -13.070099


def utc_now() -> str:
    import datetime

    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def _load_occupancy(path: Path):
    from vln.carla.north_w6_connector_search import CellGrid
    from vln.carla.north_w6_connector_search import (
        STATUS_CLEAR,
        STATUS_KNOWN,
    )

    payload = json.loads(path.read_text(encoding="utf-8"))
    nx, ny = int(payload["nx"]), int(payload["ny"])
    statuses = ["UNKNOWN"] * (nx * ny)
    for cell in payload.get("clear_cells") or ():
        statuses[int(cell["iy"]) * nx + int(cell["ix"])] = STATUS_CLEAR
    for cell in payload.get("occupied_cells") or ():
        statuses[int(cell["iy"]) * nx + int(cell["ix"])] = STATUS_KNOWN
    grid = CellGrid(
        origin_x=float(payload["origin_xy_m"][0]),
        origin_y=float(payload["origin_xy_m"][1]),
        step_m=float(payload["step_m"]),
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )
    from vln.carla.scene_adaptive_planning import ObservationView

    views = tuple(
        ObservationView(
            observation_id=str(view["observation_id"]),
            source=str(view["source"]),
            timestamp_utc=str(view["timestamp_utc"]),
            coverage_bounds_m=tuple(view["coverage_bounds_m"]),
            cell_count=int(view["cell_count"]),
            viewpoint_xy_m=view.get("viewpoint_xy_m"),
            viewpoint_yaw_deg=view.get("viewpoint_yaw_deg"),
        )
        for view in payload.get("views") or ()
    )
    return OccupancyEvidence.from_cell_grid(
        grid,
        scene_id=str(payload["scene_id"]),
        captured_at_utc=str(payload["captured_at_utc"]),
        source_run_id=str(payload["source_run_id"]),
        frame_before=int(payload["frame_before"]),
        frame_after=int(payload["frame_after"]),
        source=str(payload["source"]),
        views=views,
        evidence_refs=tuple(payload.get("evidence_refs") or ()),
        merge_notes=tuple(payload.get("merge_notes") or ()),
    )


def _probe_anomaly(world, carla_module, model, occupancy, records) -> dict:
    """Real vertical ray probe at every x~-13.07 OCCUPIED cell centre."""

    spans = []
    for item in model.objects:
        box = item.world_box
        if box is None:
            continue
        spans.append(
            (
                item.source_object_id,
                box.x_span,
                box.y_span,
                box.z_span,
            )
        )
    probes: dict[str, dict] = {}
    for record in records:
        ix, iy = int(record["ix"]), int(record["iy"])
        x = occupancy.origin_xy[0] + ix * occupancy.step_m
        y = occupancy.origin_xy[1] + iy * occupancy.step_m
        if abs(x - ANOMALY_X) > 0.05:
            continue
        cell_id = f"x{ix}_y{iy}"
        raw = world.cast_ray(
            carla_module.Location(x=x, y=y, z=6.60),
            carla_module.Location(x=x, y=y, z=5.30),
        )
        hit_list = []
        cell_hits_by_object: dict[str, list[float]] = {}
        for hit in raw:
            loc = hit.location
            hit_list.append([round(loc.x, 6), round(loc.y, 6), round(loc.z, 6)])
            for object_id, x_span, y_span, z_span in spans:
                if (
                    x_span[0] - 0.01 <= loc.x <= x_span[1] + 0.01
                    and y_span[0] - 0.01 <= loc.y <= y_span[1] + 0.01
                    and z_span[0] - 0.01 <= loc.z <= z_span[1] + 0.01
                ):
                    cell_hits_by_object.setdefault(object_id, []).append(
                        float(loc.z)
                    )
        probes[cell_id] = {
            "cell_id": cell_id,
            "ix": ix,
            "iy": iy,
            "x_m": round(x, 6),
            "y_m": round(y, 6),
            "hits": hit_list,
            "probe_hits_by_object": cell_hits_by_object,
            "api": "world.cast_ray(6.60 -> 5.30) vertical",
        }
    return {"cells": probes}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--no-probe", action="store_true")
    args = parser.parse_args()

    out_dir = Path(OUT_DIR)
    out_dir.mkdir(parents=True, exist_ok=True)
    occupancy = _load_occupancy(SOURCE_DIR / "occupancy_merged.json")
    model = load_scene_geometry(MODEL_PATH)
    capture = json.loads(CAPTURE_PATH.read_text(encoding="utf-8"))
    spec = capture.get("spec") or {}
    body = BodyVerticalModel(
        ground_top_m=float(spec["ground_top_m"]),
        body_bottom_m=float(spec["body_band_m"][0]),
        body_top_m=float(spec["body_band_m"][1]),
    )
    records = list(capture.get("cell_evidence") or ())

    probe_evidence = None
    if not args.no_probe:
        import carla

        client = carla.Client(args.host, args.port)
        client.set_timeout(30.0)
        world = client.get_world()
        live_map = world.get_map().name
        archived_map = model.world_identity.get("map_name")
        if archived_map and live_map != archived_map:
            raise RuntimeError(
                f"live map {live_map!r} does not match archived {archived_map!r}"
            )
        probe_evidence = _probe_anomaly(world, carla, model, occupancy, records)
        (out_dir / "anomaly_probe_hits.json").write_text(
            json.dumps(probe_evidence, indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        # Attach the real measured top per object to each matching cell record.
        for record in records:
            cell_id = f"x{int(record['ix'])}_y{int(record['iy'])}"
            if cell_id in probe_evidence["cells"]:
                cell = probe_evidence["cells"][cell_id]
                record["probe_hits_by_object"] = dict(
                    cell["probe_hits_by_object"]
                )
                floor_hits = [
                    hit[2]
                    for hit in cell["hits"]
                    if hit[2] <= float(spec["ground_top_m"]) + 0.05
                ]
                if floor_hits and "ground_surface_top_m" not in record:
                    record["ground_surface_top_m"] = max(floor_hits)

    report = reconcile_scene_occupancy(
        occupancy,
        model,
        body=body,
        cell_evidence=records,
        expected_scene_id=occupancy.scene_id,
        expected_frame=occupancy.frame_after,
        evidence_frame=capture.get("frame_after"),
    )
    payload = report.to_metadata(include_audited=True)
    payload["task_id"] = TASK_ID
    payload["generated_at_utc"] = utc_now()
    payload["safety"] = {
        "vehicle_control": "NONE",
        "vehicle_motion": "NONE",
        "vehicle_spawn": "NONE",
        "kernel_session": "ABSENT_BY_DESIGN",
        "permit": "ABSENT_BY_DESIGN",
        "parking_move": "NOT_CALLED",
    }
    payload["body_model_source"] = {
        "ground_top_m": spec.get("ground_top_m"),
        "body_band_m": spec.get("body_band_m"),
        "source": "artifacts/cap-18-03-02-05/baseline_capture.json:spec",
    }
    (out_dir / "occupancy_reconciliation.json").write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )

    if report.changed_cells:
        corrected = occupancy.__class__(
            **{
                **occupancy.__dict__,
                "statuses": report.corrected_statuses,
            }
        )
        corrected.save(out_dir / "occupancy_reconciled.json", include_cells=True)

    print("digest_before", report.status_digest_before)
    print("digest_after ", report.status_digest_after)
    print("counts_before", dict(report.status_counts_before))
    print("counts_after ", dict(report.status_counts_after))
    print("changed_cells", len(report.changed_cells))
    print("conflicts", list(report.conflicts))
    anomaly = [
        cell
        for cell in report.audited_cells
        if abs(cell.x_m - ANOMALY_X) <= 0.05
    ]
    for cell in anomaly:
        contributions = [
            {
                "object_id": item.object_id,
                "class": item.geometry_class,
                "top_m": round(item.physical_top_m, 6),
                "overlap_mm": round(item.top_minus_body_lower_m * 1000.0, 3),
                "body_band_hit": item.body_band_hit,
            }
            for item in cell.contributions
        ]
        print(
            cell.cell_id,
            cell.status_before,
            "->",
            cell.status_after,
            cell.decision,
            contributions,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())