"""R6: caller-side production promotion of measured directional regions."""

from __future__ import annotations

from dataclasses import replace

from vln.carla.directional_usability import DirectionalUsableRegion
from vln.carla.live_bay_geometry import promote_directional_region


def _region(**overrides) -> DirectionalUsableRegion:
    base = DirectionalUsableRegion(
        direction_id="target:test:face",
        entry_heading_rad=0.0,
        status="FEASIBLE_CANDIDATE",
        center_region=((0.0, -1.0), (1.0, -1.0), (0.5, 1.0)),
        center_aabb=(-0.0, 1.0, -1.0, 1.0),
        staging_region=((0.0, -1.0), (1.0, -1.0), (0.5, 1.0)),
        staging_aabb=(0.0, 1.0, -1.0, 1.0),
        staging_poses=((0.5, 0.0, 0.0),),
        staging_keys=frozenset({(0.5, 0.0)}),
        clearance_checks=(),
        unverified_constraint_ids=(),
        unknown_occupancy=False,
        outside_coverage=False,
        occupancy_checked=True,
        blockers=(),
        provenance={},
        production_ready=False,
        search_blockers=(),
        selected_region_unknown=False,
        selected_region_outside=False,
    )
    return replace(base, **overrides)


def test_feasible_measured_region_is_promoted() -> None:
    region = promote_directional_region(_region())
    assert region.production_ready is True


def test_unresolved_region_is_never_promoted() -> None:
    region = promote_directional_region(_region(status="UNRESOLVED"))
    assert region.production_ready is False


def test_region_with_blockers_is_never_promoted() -> None:
    region = promote_directional_region(_region(blockers=("no_valid_centre_pose",)))
    assert region.production_ready is False


def test_region_with_unverified_constraint_is_never_promoted() -> None:
    region = promote_directional_region(
        _region(unverified_constraint_ids=("edge_visual",))
    )
    assert region.production_ready is False


def test_region_without_measured_occupancy_is_never_promoted() -> None:
    region = promote_directional_region(_region(occupancy_checked=False))
    assert region.production_ready is False


def test_region_with_empty_geometry_is_never_promoted() -> None:
    region = promote_directional_region(
        _region(center_region=(), staging_poses=())
    )
    assert region.production_ready is False


def test_search_diagnostics_do_not_block_measured_region() -> None:
    # Search-space rejections elsewhere are diagnostics, not selected-region
    # evidence; they must not prevent promotion of the measured selected region.
    region = promote_directional_region(
        _region(
            search_blockers=("occupancy_unknown_or_occupied_poses_rejected",),
            unknown_occupancy=False,
            outside_coverage=False,
        )
    )
    assert region.production_ready is True
