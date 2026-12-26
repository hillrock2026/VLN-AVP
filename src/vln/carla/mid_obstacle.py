"""CLI translation for the existing mid-segment obstacle trigger.

``carla_vln_navigate`` already spawns a real static obstruction from inside the
Kernel-invoked driving segment (``_spawn_demo_obstacle`` +
``_apply_obstacle_triggers``). This module only turns the graph runner's
configuration into that script's arguments; it contains no obstacle manager,
no world access and no state.
"""

from __future__ import annotations

import math

__all__ = ["DEFAULT_MID_OBSTACLE_BLUEPRINT", "mid_obstacle_argv"]

DEFAULT_MID_OBSTACLE_BLUEPRINT = "static.prop.trafficcone01"


def mid_obstacle_argv(
    *,
    round_index: int,
    edge: str,
    edge_s: float,
    trigger_edge_s: float,
    blueprint: str = DEFAULT_MID_OBSTACLE_BLUEPRINT,
    z: float = 5.8,
    yaw_offset_deg: float = 90.0,
) -> list[str]:
    """Translate a mid-obstacle request into navigation CLI arguments.

    ``round_index == 0`` disables the feature and returns no arguments. The
    validation mirrors the navigation parser so a bad configuration fails
    before any vehicle motion.
    """

    if type(round_index) is not int or round_index < 0:
        raise ValueError("mid obstacle round must be a non-negative int")
    if round_index == 0:
        return []
    parts = str(edge).split(",")
    if len(parts) != 2:
        raise ValueError("mid obstacle edge must be 'FROM,TO'")
    from_node, to_node = parts[0].strip(), parts[1].strip()
    if not from_node or not to_node:
        raise ValueError("mid obstacle edge must be 'FROM,TO'")
    for name, value in (
        ("edge_s", edge_s),
        ("trigger_edge_s", trigger_edge_s),
        ("z", z),
        ("yaw_offset_deg", yaw_offset_deg),
    ):
        if type(value) not in (int, float) or not math.isfinite(float(value)):
            raise ValueError(f"mid obstacle {name} must be finite")
    if edge_s <= 0.0 or trigger_edge_s < 0.0 or trigger_edge_s >= edge_s:
        raise ValueError("mid obstacle trigger must be in [0, edge_s)")
    if not 4.0 <= float(z) <= 8.0:
        raise ValueError("mid obstacle z must be in [4.0, 8.0]")
    if type(blueprint) is not str or not blueprint.strip():
        raise ValueError("mid obstacle blueprint must be non-blank")
    return [
        "--mid-obstacle-round",
        str(round_index),
        "--mid-obstacle-edge",
        f"{from_node},{to_node}",
        "--mid-obstacle-edge-s",
        f"{float(edge_s):.6f}",
        "--mid-obstacle-trigger-edge-s",
        f"{float(trigger_edge_s):.6f}",
        "--mid-obstacle-blueprint",
        blueprint,
        "--mid-obstacle-z",
        f"{float(z):.6f}",
        "--mid-obstacle-yaw-offset-deg",
        f"{float(yaw_offset_deg):.6f}",
    ]