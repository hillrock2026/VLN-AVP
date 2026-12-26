"""CAP-15-DEMO-01-02: the new motion binding against the REAL kernel_host.

``build_kernel_dispatch_delegate`` is a real :class:`KernelMotionDelegate` whose
stage calls ``KernelSessionLink.dispatch_motion``. This test drives it against
the compiled ``kernel_host`` binary with the real IPC envelope, the real
single-use bridge permit and the real context-revision guard. The bridge handler
is a fake CARLA (no vehicle, no simulator), exactly like the CAP-13-01-02
integration tests; everything up to the handler is real.
"""

from __future__ import annotations

import pytest

from vln.skills.kernel_motion import (
    MotionBinding,
    MotionDispatchRequest,
    build_kernel_dispatch_delegate,
)

# Reuse the real-Kernel fixture + fake CARLA handler from the CAP-13 tests.
from test_cap13_01_02_kernel_session import (  # noqa: F401
    SESSION_ID,
    _intent,
    kernel_session,
)

pytestmark = pytest.mark.integration

SKILL = "vln.motion.approach"
NODE = "execute_approach"


def _builder(inputs):
    return MotionBinding(
        request=MotionDispatchRequest(
            intent=_intent("cap15-02"),
            node_id=NODE,
            skill_id=SKILL,
            request_id="cap15-02-motion-r1",
            domain={"frontier": [NODE]},
            permit_context={"source": "cap15-demo01-02-it"},
        )
    )


def test_new_binding_reaches_real_kernel_parking_move(kernel_session):
    link = kernel_session["link"]
    vehicle = kernel_session["vehicle"]
    delegate = build_kernel_dispatch_delegate(
        link, skill_id=SKILL, binding_builder=_builder, graph_id="requirements:it"
    )

    result = delegate({"x": 0.0})

    assert result["outcome"] == "OK"
    assert result["motion_result"]["outcome"] == "COMPLETED"
    assert result["kernel_motion"]["session_id"] == SESSION_ID
    assert result["kernel_motion"]["capability_id"] == "parking.move"
    assert result["kernel_motion"]["node_id"] == NODE
    assert result["kernel_motion"]["skill_id"] == SKILL
    assert result["kernel_motion"]["request_id"] == "cap15-02-motion-r1"
    # Real Kernel-confirmed execution feedback, including the bridge vehicle.
    assert result["kernel_executions"]
    evidence = result["kernel_executions"][0]
    assert evidence["moved_m"] == pytest.approx(1.5)
    assert evidence["vehicle"]["post_state"]["x"] == pytest.approx(1.5)
    assert len(vehicle.calls) == 1
    # The Kernel advanced the session context revision for this execution.
    assert (
        evidence["context_revision_after"]
        > (evidence["context_revision_before"] or 0)
    )


def test_real_kernel_rejects_stale_revision_and_moves_nothing(kernel_session):
    link = kernel_session["link"]
    vehicle = kernel_session["vehicle"]

    def stale_builder(inputs):
        return MotionBinding(
            request=MotionDispatchRequest(
                intent=_intent("cap15-02-stale"),
                node_id=NODE,
                skill_id=SKILL,
                request_id="cap15-02-motion-stale",
                expected_revision=10_000,
            )
        )

    delegate = build_kernel_dispatch_delegate(
        link, skill_id=SKILL, binding_builder=stale_builder, graph_id="requirements:it"
    )
    result = delegate({})

    # The Kernel refused the stale revision; the stage is a hard failure and
    # the CARLA handler never ran.
    assert result["outcome"] != "OK"
    assert result["motion_result"]["outcome"] == "DENIED"
    assert result["kernel_executions"] == []
    assert vehicle.calls == []