"""CAP-17.02-03-02C tests: evidence fusion and target boundary verification.

Real 02A/02B archived evidence is used for the end-to-end fusion tests. Small
production dataclass fixtures isolate occupancy semantic/confidence branches and
boundary visibility/conflict branches. No CARLA call or vehicle motion is made.
"""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.evidence_fusion import (
    BoundaryEdgeStatus,
    BoundaryStatus,
    FusionFrame,
    FusionResult,
    FusionStatus,
    OccupancyCellObservation,
    OccupancyCellStatus,
    OccupancyFrame,
    boundary_frames_from_observation,
    boundary_frames_from_source_bundle,
    fuse_evidence,
    fuse_occupancy,
    fuse_target_boundary,
    load_boundary_geometry,
    occupancy_frame_from_capture,
    validate_fusion_result,
)
from vln.skills.evidence_gap import EvidenceGapReport
from vln.skills.reobservation import (
    AssociationStatus,
    ObservationResult,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
A_DIR = REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-A-boundary"
B_DIR = REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-B-route-unknown"
BAY = (
    REPO_ROOT
    / "docs/evidence/cap-15-auto-skill-demo-01b/feasibility-east11-r2/bay_geometry.json"
)
FLOOR_Z = 5.82


def _report(directory: Path) -> EvidenceGapReport:
    return EvidenceGapReport.load(
        directory / "source_02a/evidence_gap_report.json",
        requests_path=directory / "source_02a/reobservation_requests.json",
    )


def _observation(directory: Path) -> ObservationResult:
    return ObservationResult.load(directory / "observation_result.json")


def _bbox(directory: Path) -> list[float] | None:
    payload = json.loads(
        (directory / "request_consumption.json").read_text(encoding="utf-8")
    )
    observation = _observation(directory)
    for item in payload.get("consumed", ()):
        if item.get("request_id") == observation.request_id:
            return item.get("observation_region", {}).get("bbox_xy_m")
    return None


def _a_inputs():
    report = _report(A_DIR)
    observation = _observation(A_DIR)
    bay = load_boundary_geometry(BAY)
    frames = boundary_frames_from_source_bundle(
        A_DIR / "source_02a/scene_evidence_bundle.json", repo_root=REPO_ROOT
    ) + boundary_frames_from_observation(observation, repo_root=REPO_ROOT)
    return report, observation, bay, frames


def _b_inputs():
    report = _report(B_DIR)
    observation = _observation(B_DIR)
    bay = load_boundary_geometry(BAY)
    boundary_frames = boundary_frames_from_source_bundle(
        B_DIR / "source_02a/scene_evidence_bundle.json", repo_root=REPO_ROOT
    )
    occupancy_frames = (
        occupancy_frame_from_capture(
            B_DIR / "source_02a/occupancy.json",
            B_DIR / "source_02a/occupancy_capture.json",
            label="02A_SOURCE",
            observation_id="source",
            request_id="",
            associated=True,
            scene_id=report.scene_id,
            scene_revision=report.scene_revision,
            repo_root=REPO_ROOT,
        ),
        occupancy_frame_from_capture(
            B_DIR / "occupancy.json",
            B_DIR / "occupancy_capture.json",
            label="02B_NEW",
            observation_id=observation.observation_id,
            request_id=observation.request_id,
            associated=(
                observation.association_status == AssociationStatus.ASSOCIATED
            ),
            scene_id=observation.scene_id,
            scene_revision=observation.scene_revision,
            repo_root=REPO_ROOT,
        ),
    )
    return report, observation, bay, boundary_frames, occupancy_frames


def _fuse_real_a():
    report, observation, bay, frames = _a_inputs()
    return fuse_evidence(
        report=report,
        observations=(observation,),
        boundary_geometry=bay,
        boundary_frames=frames,
        boundary_requested=True,
        occupancy_requested=False,
        target_polygon=bay["bay"]["slot_polygon"],
        floor_z_m=FLOOR_Z,
    )


def _fuse_real_b():
    report, observation, bay, frames, occupancy = _b_inputs()
    return fuse_evidence(
        report=report,
        observations=(observation,),
        boundary_geometry=bay,
        boundary_frames=frames,
        occupancy_frames=occupancy,
        boundary_requested=True,
        occupancy_requested=True,
        target_polygon=bay["bay"]["slot_polygon"],
        floor_z_m=FLOOR_Z,
        request_bbox=_bbox(B_DIR),
    )


def _polygon_edges(polygon):
    return [
        (polygon[index], polygon[(index + 1) % len(polygon)])
        for index in range(len(polygon))
    ]


def _full_geometry(polygon, *, verified=True, extra_edge=None):
    segments = []
    for index, (start, end) in enumerate(_polygon_edges(polygon)):
        segments.append(
            {
                "edge_id": f"seg-{index}",
                "start_m": [round(start[0], 6), round(start[1], 6)],
                "end_m": [round(end[0], 6), round(end[1], 6)],
                "kind": "painted",
                "source": "live:test_measured",
            }
        )
    if extra_edge is not None:
        start, end = _polygon_edges(polygon)[extra_edge]
        segments.append(
            {
                "edge_id": "seg-conflict",
                "start_m": [round(start[0], 6), round(start[1], 6)],
                "end_m": [round(end[0], 6), round(end[1], 6)],
                "kind": "collision",
                "source": "live:test_conflicting",
            }
        )
    return {
        "bay": {
            "bay_id": "test-bay",
            "slot_node_id": "test-slot",
            "slot_polygon": [list(point) for point in polygon],
            "boundary_segments": segments,
            "verified_boundary": verified,
            "unresolved": [] if verified else ["test_unresolved"],
        },
        "path": "<test>",
        "sha256": "0" * 64,
    }


def _occ_frame(
    label,
    statuses,
    *,
    associated=True,
    frame_after=100,
    scene="scene",
    revision="rev",
    origin=(0.0, 0.0),
    step=1.0,
):
    cells = {}
    for index, status in enumerate(statuses):
        ix = index % 2
        iy = index // 2
        cells[(ix, iy)] = OccupancyCellObservation(
            label=label,
            observation_id=label,
            frame_id=frame_after,
            status=status,
            capture_status="TEST",
            cause=None,
            conflict=status == OccupancyCellStatus.CONFLICT,
            evidence_id=f"{label}:x{ix}_y{iy}",
        )
    return OccupancyFrame(
        label=label,
        observation_id=label,
        request_id="req",
        associated=associated,
        scene_id=scene,
        scene_revision=revision,
        frame_before=frame_after - 10,
        frame_after=frame_after,
        captured_at_utc="2026-12-05T00:00:00+00:00",
        source_run_id=label,
        origin_xy=origin,
        step_m=step,
        nx=2,
        ny=2,
        cells=cells,
        evidence_sha256="a" * 64,
        evidence_path=None,
    )


# ---------------------------------------------------------------------------
# Real end-to-end fusion
# ---------------------------------------------------------------------------


def test_real_boundary_fusion_a() -> None:
    result = _fuse_real_a()
    assert result.target_id == "east11"
    assert result.candidate_id
    assert result.boundary is not None
    assert result.boundary.status == BoundaryStatus.PARTIAL
    assert result.boundary.verified_edge_indices == (0,)
    assert len(result.boundary.unverified_edge_indices) == 3
    assert result.boundary.source_verified_boundary is False
    assert result.boundary.edges[0].status == BoundaryEdgeStatus.VERIFIED
    assert result.boundary.edges[0].new_verified_frame_ids
    assert result.status == FusionStatus.CONFLICT
    assert any(
        conflict.kind == "SOURCE_EVIDENCE_CONFLICT"
        for conflict in result.conflicts
    )


def test_real_occupancy_fusion_b() -> None:
    result = _fuse_real_b()
    assert result.occupancy is not None
    assert result.occupancy.status == FusionStatus.COMPLETE
    assert result.occupancy.inside_request_cells == 174
    assert result.occupancy.inside_status_counts == {
        OccupancyCellStatus.CLEAR: 174
    }
    assert result.occupancy.unknown_preserved == 178
    assert result.occupancy.conflict_cells == 0
    assert result.occupancy.new_observation_present is True
    # The real route-UNKNOWN request cells are resolved by the new occupancy;
    # grid cells outside the requested region remain UNKNOWN.
    inside = [
        cell for cell in result.occupancy.cells if cell.inside_request_region
    ]
    assert inside and all(cell.status == OccupancyCellStatus.CLEAR for cell in inside)
    outside_unknown = [
        cell
        for cell in result.occupancy.cells
        if not cell.inside_request_region
        and cell.status == OccupancyCellStatus.UNKNOWN
    ]
    assert outside_unknown
    assert result.boundary is not None
    assert result.boundary.status == BoundaryStatus.PARTIAL


def test_real_fusion_validation_and_no_readiness_claim() -> None:
    for result in (_fuse_real_a(), _fuse_real_b()):
        validation = validate_fusion_result(result)
        assert validation["ok"] is True, validation
        metadata = result.to_metadata(include_cells=False)
        assert "graph_readiness" not in metadata
        assert "execution_ready" not in metadata
        assert metadata["semantic_note"].startswith("evidence fusion only")


def test_real_fusion_preserves_source_conflict() -> None:
    result = _fuse_real_a()
    conflicts = [
        item for item in result.conflicts
        if item.kind == "SOURCE_EVIDENCE_CONFLICT"
    ]
    assert len(conflicts) == 1
    assert conflicts[0].status == "UNRESOLVED"
    assert "CLEARANCE_SCENE_IDENTITY_MISMATCH" in json.dumps(
        conflicts[0].details
    )


# ---------------------------------------------------------------------------
# Boundary verification branches
# ---------------------------------------------------------------------------


def test_boundary_verified_path() -> None:
    report, observation, bay, frames = _a_inputs()
    polygon = bay["bay"]["slot_polygon"]
    geometry = _full_geometry(polygon, verified=True)
    new_frames = tuple(
        frame for frame in frames if frame.source == "observation"
    )
    boundary, conflicts = fuse_target_boundary(
        target_id="east11",
        polygon=polygon,
        boundary_geometry=geometry,
        frames=new_frames,
        floor_z_m=FLOOR_Z,
        requested=True,
        source_geometry_status="valid",
    )
    assert boundary.status == BoundaryStatus.VERIFIED
    assert len(boundary.verified_edge_indices) == 4
    assert conflicts == []


def test_boundary_without_new_frame_is_partial() -> None:
    report, observation, bay, frames = _a_inputs()
    polygon = bay["bay"]["slot_polygon"]
    geometry = _full_geometry(polygon, verified=True)
    source_frames = tuple(
        frame for frame in frames if frame.source == "source_bundle"
    )
    boundary, _ = fuse_target_boundary(
        target_id="east11",
        polygon=polygon,
        boundary_geometry=geometry,
        frames=source_frames,
        floor_z_m=FLOOR_Z,
        requested=True,
        source_geometry_status="valid",
    )
    assert boundary.status == BoundaryStatus.PARTIAL
    assert boundary.edges[0].status == BoundaryEdgeStatus.PARTIAL
    assert "NO_ASSOCIATED_NEW_OBSERVATION_VISIBLE" in boundary.edges[0].reasons


def test_boundary_occlusion_blocks_verification() -> None:
    report, observation, bay, frames = _a_inputs()
    polygon = bay["bay"]["slot_polygon"]
    geometry = _full_geometry(polygon, verified=True)
    new = next(
        frame for frame in frames if frame.source == "observation"
    )
    occluded = replace(
        new,
        occlusion_verified=False,
        critical_occluded_ratio=0.4,
    )
    boundary, _ = fuse_target_boundary(
        target_id="east11",
        polygon=polygon,
        boundary_geometry=geometry,
        frames=(occluded,),
        floor_z_m=FLOOR_Z,
        requested=True,
        source_geometry_status="valid",
    )
    assert boundary.status == BoundaryStatus.PARTIAL
    assert boundary.edges[0].status == BoundaryEdgeStatus.PARTIAL
    assert boundary.edges[0].new_verified_frame_ids == ()


def test_boundary_conflicting_supports() -> None:
    report, observation, bay, frames = _a_inputs()
    polygon = bay["bay"]["slot_polygon"]
    geometry = _full_geometry(polygon, verified=True, extra_edge=0)
    boundary, conflicts = fuse_target_boundary(
        target_id="east11",
        polygon=polygon,
        boundary_geometry=geometry,
        frames=frames,
        floor_z_m=FLOOR_Z,
        requested=True,
        source_geometry_status="valid",
    )
    assert boundary.status == BoundaryStatus.CONFLICT
    assert boundary.edges[0].status == BoundaryEdgeStatus.CONFLICT
    assert any(item.kind == "BOUNDARY_SUPPORT_CONFLICT" for item in conflicts)


def test_boundary_source_flag_false_prevents_verified() -> None:
    report, observation, bay, frames = _a_inputs()
    polygon = bay["bay"]["slot_polygon"]
    geometry = _full_geometry(polygon, verified=False)
    new_frames = tuple(
        frame for frame in frames if frame.source == "observation"
    )
    boundary, _ = fuse_target_boundary(
        target_id="east11",
        polygon=polygon,
        boundary_geometry=geometry,
        frames=new_frames,
        floor_z_m=FLOOR_Z,
        requested=True,
        source_geometry_status="estimated",
    )
    assert boundary.status == BoundaryStatus.PARTIAL
    assert "SOURCE_BOUNDARY_FLAG_FALSE" in boundary.reasons


# ---------------------------------------------------------------------------
# Occupancy semantics / confidence
# ---------------------------------------------------------------------------


def test_occupancy_clear_clear() -> None:
    result, conflicts = fuse_occupancy(
        frames=(
            _occ_frame("02A_SOURCE", [OccupancyCellStatus.CLEAR]),
            _occ_frame("02B_NEW", [OccupancyCellStatus.CLEAR]),
        ),
        requested=True,
    )
    cell = result.cells[0]
    assert cell.status == OccupancyCellStatus.CLEAR
    assert cell.confidence == 1.0
    assert conflicts == []


def test_occupancy_unknown_then_new_clear_resolves() -> None:
    result, _ = fuse_occupancy(
        frames=(
            _occ_frame("02A_SOURCE", [OccupancyCellStatus.UNKNOWN]),
            _occ_frame("02B_NEW", [OccupancyCellStatus.CLEAR]),
        ),
        requested=True,
    )
    cell = result.cells[0]
    assert cell.status == OccupancyCellStatus.CLEAR
    assert cell.confidence == 0.6
    assert cell.resolved_unknown is True
    assert result.resolved_unknown_cells == 1


def test_occupancy_clear_then_new_unknown_stays_unknown() -> None:
    result, _ = fuse_occupancy(
        frames=(
            _occ_frame("02A_SOURCE", [OccupancyCellStatus.CLEAR]),
            _occ_frame("02B_NEW", [OccupancyCellStatus.UNKNOWN]),
        ),
        requested=True,
    )
    cell = result.cells[0]
    assert cell.status == OccupancyCellStatus.UNKNOWN
    assert cell.confidence == 0.3
    assert result.unknown_preserved == 1


def test_occupancy_clear_vs_occupied_is_conflict() -> None:
    result, conflicts = fuse_occupancy(
        frames=(
            _occ_frame("02A_SOURCE", [OccupancyCellStatus.CLEAR]),
            _occ_frame("02B_NEW", [OccupancyCellStatus.OCCUPIED]),
        ),
        requested=True,
    )
    cell = result.cells[0]
    assert cell.status == OccupancyCellStatus.CONFLICT
    assert cell.conflict is True
    assert result.conflict_cells == 1
    assert result.status == FusionStatus.CONFLICT
    assert any(item.kind == "OCCUPANCY_CELL_STATUS_CONFLICT" for item in conflicts)


def test_occupancy_occupied_plus_unknown_is_occupied() -> None:
    result, _ = fuse_occupancy(
        frames=(
            _occ_frame("02A_SOURCE", [OccupancyCellStatus.OCCUPIED]),
            _occ_frame("02B_NEW", [OccupancyCellStatus.UNKNOWN]),
        ),
        requested=True,
    )
    assert result.cells[0].status == OccupancyCellStatus.OCCUPIED


def test_occupancy_outside_and_ego_semantics() -> None:
    result, _ = fuse_occupancy(
        frames=(
            _occ_frame("02A_SOURCE", [OccupancyCellStatus.OUTSIDE, OccupancyCellStatus.EGO_SELF]),
            _occ_frame("02B_NEW", [OccupancyCellStatus.OUTSIDE, OccupancyCellStatus.EGO_SELF]),
        ),
        requested=True,
    )
    statuses = {cell.ix: cell.status for cell in result.cells}
    assert statuses[0] == OccupancyCellStatus.OUTSIDE
    assert statuses[1] == OccupancyCellStatus.EGO_SELF


def test_occupancy_without_new_observation_is_insufficient() -> None:
    result, _ = fuse_occupancy(
        frames=(_occ_frame("02A_SOURCE", [OccupancyCellStatus.CLEAR]),),
        requested=True,
    )
    assert result.status == FusionStatus.INSUFFICIENT_EVIDENCE
    assert "NO_NEW_ASSOCIATED_OCCUPANCY_OBSERVATION" in result.reasons


def test_occupancy_unassociated_new_frame_is_insufficient() -> None:
    result, _ = fuse_occupancy(
        frames=(
            _occ_frame("02A_SOURCE", [OccupancyCellStatus.CLEAR]),
            _occ_frame(
                "02B_NEW",
                [OccupancyCellStatus.CLEAR],
                associated=False,
            ),
        ),
        requested=True,
    )
    assert result.status == FusionStatus.INSUFFICIENT_EVIDENCE
    assert result.new_observation_present is False


def test_occupancy_unknown_preserved_count() -> None:
    result, _ = fuse_occupancy(
        frames=(
            _occ_frame(
                "02A_SOURCE",
                [OccupancyCellStatus.UNKNOWN, OccupancyCellStatus.CLEAR],
            ),
            _occ_frame(
                "02B_NEW",
                [OccupancyCellStatus.UNKNOWN, OccupancyCellStatus.CLEAR],
            ),
        ),
        requested=True,
    )
    assert result.unknown_preserved == 1
    assert result.status_counts[OccupancyCellStatus.CLEAR] == 1


# ---------------------------------------------------------------------------
# Fail-closed input validation
# ---------------------------------------------------------------------------


def test_unassociated_observation_fails_closed() -> None:
    report, observation, bay, frames = _a_inputs()
    bad = replace(observation, association_status=AssociationStatus.UNASSOCIATED)
    result = fuse_evidence(
        report=report,
        observations=(bad,),
        boundary_geometry=bay,
        boundary_frames=frames,
        target_polygon=bay["bay"]["slot_polygon"],
        floor_z_m=FLOOR_Z,
    )
    assert result.status == FusionStatus.FAILED
    assert any("OBSERVATION_NOT_ASSOCIATED" in item for item in result.input_errors)
    assert result.boundary is None


def test_candidate_mismatch_fails_closed() -> None:
    report, observation, bay, frames = _a_inputs()
    bad = replace(observation, candidate_id="other-candidate")
    result = fuse_evidence(
        report=report,
        observations=(bad,),
        boundary_geometry=bay,
        boundary_frames=frames,
        target_polygon=bay["bay"]["slot_polygon"],
        floor_z_m=FLOOR_Z,
    )
    assert result.status == FusionStatus.FAILED
    assert any("CANDIDATE_MISMATCH" in item for item in result.input_errors)


def test_scene_mismatch_fails_closed() -> None:
    report, observation, bay, frames = _a_inputs()
    bad = replace(observation, scene_id="other-scene")
    result = fuse_evidence(
        report=report,
        observations=(bad,),
        boundary_geometry=bay,
        boundary_frames=frames,
        target_polygon=bay["bay"]["slot_polygon"],
        floor_z_m=FLOOR_Z,
    )
    assert result.status == FusionStatus.FAILED
    assert any("SCENE_ID_MISMATCH" in item for item in result.input_errors)


def test_gap_not_in_report_fails_closed() -> None:
    report, observation, bay, frames = _a_inputs()
    bad = replace(observation, gap_ids=("missing-gap",))
    result = fuse_evidence(
        report=report,
        observations=(bad,),
        boundary_geometry=bay,
        boundary_frames=frames,
        target_polygon=bay["bay"]["slot_polygon"],
        floor_z_m=FLOOR_Z,
    )
    assert result.status == FusionStatus.FAILED
    assert "OBSERVATION_GAP_NOT_IN_REPORT" in result.input_errors


def test_boundary_frame_sha_mismatch_fails_closed() -> None:
    report, observation, bay, frames = _a_inputs()
    mismatched = replace(
        frames[0],
        provenance={
            **dict(frames[0].provenance),
            "file_sha256_matches": False,
        },
    )
    result = fuse_evidence(
        report=report,
        observations=(observation,),
        boundary_geometry=bay,
        boundary_frames=(mismatched,),
        target_polygon=bay["bay"]["slot_polygon"],
        floor_z_m=FLOOR_Z,
    )
    assert result.status == FusionStatus.FAILED
    assert any(
        "BOUNDARY_FRAME_SHA256_MISMATCH" in item
        for item in result.input_errors
    )


# ---------------------------------------------------------------------------
# Persistence / no mutation
# ---------------------------------------------------------------------------


def test_fusion_result_persistence(tmp_path) -> None:
    result = _fuse_real_b()
    path = result.save(tmp_path / "fusion_result.json")
    payload = json.loads(path.read_text(encoding="utf-8"))
    loaded = FusionResult.from_metadata(payload)
    assert loaded.to_metadata() == result.to_metadata()


def test_fusion_does_not_mutate_inputs() -> None:
    report, observation, bay, frames = _a_inputs()
    before_report = report.to_metadata()
    before_observation = observation.to_metadata()
    fuse_evidence(
        report=report,
        observations=(observation,),
        boundary_geometry=bay,
        boundary_frames=frames,
        target_polygon=bay["bay"]["slot_polygon"],
        floor_z_m=FLOOR_Z,
    )
    assert report.to_metadata() == before_report
    assert observation.to_metadata() == before_observation