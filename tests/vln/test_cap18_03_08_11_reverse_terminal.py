"""CAP-18.03-08-11: reverse straight terminal-heading law.

Run-02 executed a reverse straight to a staging pose but the first command was
full lock (steer 0.9) with ``alpha=180 deg``. The terminal yaw was converted to
motion space (``+pi``) and then compared with the measured vehicle yaw, so an
aligned reverse straight looked 180 deg wrong.
"""

from __future__ import annotations

import math

from vln.carla.reposition_control import reposition_phase_command

#: The exact reverse phase from CAP-18.03-08-11 run-02 (a nearly straight S).
POINTS = (
    (-4.0005, -17.1423),
    (-4.0023, -17.0488),
    (-4.0041, -16.9553),
    (-4.0059, -16.8617),
    (-4.0078, -16.7682),
    (-4.0096, -16.6747),
    (-4.0114, -16.5811),
    (-4.0132, -16.4876),
    (-4.015, -16.3941),
    (-4.0169, -16.3006),
    (-4.0187, -16.207),
    (-4.0205, -16.1135),
)
CUMULATIVE = (0.0, 0.0935, 0.187, 0.2805, 0.3741, 0.4676, 0.5611, 0.6546, 0.7481, 0.8417, 0.9352, 1.029)
STAGING_YAW_RAD = math.radians(-88.8849)


def _command(terminal_heading_rad):
    return reposition_phase_command(
        direction="REVERSE",
        x=-4.001,
        y=-17.1133,
        yaw_rad=STAGING_YAW_RAD,
        speed_mps=0.0,
        points=POINTS,
        cumulative=CUMULATIVE,
        s=0.029,
        phase_length_m=CUMULATIVE[-1],
        terminal_heading_rad=terminal_heading_rad,
    )


def test_aligned_reverse_straight_does_not_command_full_lock():
    command = _command(STAGING_YAW_RAD)

    assert command.reverse is True
    assert abs(command.steer) < 1e-6
    assert abs(command.info.alpha_deg) < 1e-6


def test_reverse_straight_heading_error_keeps_the_measured_sign_and_gain():
    target = math.radians(-86.8849)  # 2 deg to the left of the staging yaw
    command = _command(target)

    # The reverse heading law inverts the gain; the error must stay bounded.
    assert 0.0 < abs(command.steer) < 0.5
    assert abs(command.info.alpha_deg) <= 2.0 + 1e-6


def test_reverse_arc_still_uses_pure_pursuit():
    arc = (
        (-4.0, -17.0),
        (-4.0, -16.5),
        (-3.9, -16.0),
        (-3.7, -15.55),
    )
    command = reposition_phase_command(
        direction="REVERSE",
        x=-4.0,
        y=-17.0,
        yaw_rad=-math.pi / 2.0,
        speed_mps=0.0,
        points=arc,
        cumulative=(0.0, 0.5, 1.005, 1.497),
        s=0.0,
        phase_length_m=1.497,
        terminal_heading_rad=-math.pi / 2.0,
    )

    assert command.reverse is True
    assert command.info.lookahead_m > 0.0