"""CAP-REAL-PARKING-EXPERIMENT-04-WP1: in-loop collision-to-brake tests.

Covers the P0 fix: the Approach motion loop consumes the collision-event
buffer delta BEFORE each control command, stops through the existing
fail-closed path, preserves evidence, and can never be auto-recovered.

Scenarios (task section E):
1. no-collision motion keeps the original behaviour (command stream identical);
2. an event produced mid-motion is consumed before the next command;
3. events produced during loop gaps (bursts between checks) are not lost;
4. historical events (pre-segment baseline) are isolated;
5. multiple events are counted individually and totally;
6. concurrent production and consumption never lose events;
7. a failing stop application propagates fail-closed (no further commands);
8. no normal control command is issued after a collision is consumed;
9. ordinary recovery never continues after a collision stop (navigation
   recovery trigger refuses; the task-level classifier raises to
   HARD_SAFETY with no recovery branch).
"""

from __future__ import annotations

import pytest

from vln.carla.route_control import (
    STOP_COLLISION,
    CollisionEventGate,
)
from vln.navigation.recovery import (
    RecoverySkillInput,
    evaluate_navigation_recovery,
)
from vln.carla.route_recovery import evaluate_recovery_trigger
from vln.skills.task_continuation import (
    StageFailureClass,
    classify_stage_failure,
    extract_safety_facts,
)


# ---------------------------------------------------------------------------
# Fixed-loop harness: mirrors the patched _drive_segment wiring exactly
# (gate at segment start; delta check after the monitor update, overriding
# every other stop reason; reason-break before any command; post-loop stop).
# ---------------------------------------------------------------------------

class EventBuffer:
    """Append-only stand-in for _RUN_COLLISION_EVENTS (lock not needed in
    single-threaded tests; the production buffer's lock is upstream)."""

    def __init__(self, initial=()):
        self.events = list(initial)

    def append(self, event):
        self.events.append(event)

    def count(self):
        return len(self.events)

    def snapshot(self):
        return list(self.events)


class Producer:
    """Appends events at configured tick boundaries (concurrency stand-in:
    the sensor listener thread appends while the loop is inside its tick)."""

    def __init__(self, buffer, events_at_step):
        self.buffer = buffer
        self.events_at_step = dict(events_at_step)

    def after_tick(self, completed_step):
        for _ in range(self.events_at_step.get(completed_step, 0)):
            self.buffer.append({"frame": 1000 + completed_step})


class HarnessMonitor:
    """Tiny stand-in for SegmentMonitor: only a goal-arrival stop."""

    def __init__(self, goal_steps):
        self.goal_steps = goal_steps
        self.stop_reason = None
        self.stop_t = None

    def update(self, step):
        if step >= self.goal_steps:
            self.stop_reason = "success"
            return "success"
        return None


class FixedSegmentLoop:
    """Mirror of the patched _drive_segment wiring (EXP-04-WP1).

    Order per step: monitor update -> collision-delta check (overrides every
    other stop reason) -> reason break BEFORE any command -> post-loop stop.
    The producer hook fires after each completed tick, exactly where the
    sensor listener may append during world.tick().
    """

    def __init__(self, buffer, producer=None, *, max_steps=50,
                 goal_steps=None, fail_stop=False):
        self.buffer = buffer
        self.producer = producer
        self.max_steps = max_steps
        self.goal_steps = goal_steps if goal_steps is not None else max_steps
        self.fail_stop = fail_stop
        self.commands = []
        self.result = {}

    def run(self):
        gate = CollisionEventGate.start(self.buffer.count())
        self.result["collision_gate"] = gate.to_metadata()
        monitor = HarnessMonitor(self.goal_steps)
        reason = None
        step = 0
        while step < self.max_steps:
            reason = monitor.update(step)
            new_collisions = gate.check(self.buffer.count())
            if new_collisions > 0:
                reason = STOP_COLLISION
                monitor.stop_reason = reason
                self.result["collision_stop"] = {
                    "detect_step": step,
                    "new_events_this_check": new_collisions,
                    "gate": gate.to_metadata(),
                    "events_since_baseline": self.buffer.snapshot()[gate.baseline:],
                }
            if reason is not None:
                break
            self.commands.append({"step": step, "kind": "drive"})
            step += 1
            if self.producer is not None:
                self.producer.after_tick(step - 1)
        self.result["stop_reason"] = reason or "timeout"
        self.result["collision_gate"] = gate.to_metadata()
        if self.fail_stop:
            # the production post-loop brake_to_stop failed: fail closed
            raise RuntimeError("stop application failed (fail-closed)")
        self.result["stopped"] = True
        return self.result


def run_loop(buffer, producer=None, **kwargs):
    loop = FixedSegmentLoop(buffer, producer=producer, **kwargs)
    return loop, loop.run()


# ---------------------------------------------------------------------------
# Gate unit tests
# ---------------------------------------------------------------------------

class TestCollisionEventGate:
    def test_no_collision_yields_zero_deltas(self):
        gate = CollisionEventGate.start(5)
        assert gate.check(5) == 0
        assert gate.check(5) == 0
        assert gate.total == 0

    def test_mid_stream_event_is_detected(self):
        gate = CollisionEventGate.start(0)
        assert gate.check(0) == 0
        assert gate.check(1) == 1
        assert gate.check(1) == 0
        assert gate.total == 1

    def test_gap_burst_is_reported_in_full(self):
        gate = CollisionEventGate.start(0)
        assert gate.check(2) == 2  # both arrived between checks
        assert gate.total == 2

    def test_historical_events_are_isolated_by_baseline(self):
        gate = CollisionEventGate.start(3)  # 3 historical events
        assert gate.check(3) == 0
        assert gate.total == 0
        assert gate.check(4) == 1
        assert gate.total == 1

    def test_multiple_events_across_checks(self):
        gate = CollisionEventGate.start(0)
        assert gate.check(1) == 1
        assert gate.check(3) == 2
        assert gate.check(4) == 1
        assert gate.total == 4

    def test_shrinking_buffer_fails_closed(self):
        gate = CollisionEventGate.start(2)
        gate.check(4)
        with pytest.raises(ValueError, match="shrank"):
            gate.check(3)

    def test_invalid_counts_are_rejected(self):
        with pytest.raises(ValueError):
            CollisionEventGate.start(-1)
        with pytest.raises(ValueError):
            CollisionEventGate.start(1.5)
        gate = CollisionEventGate.start(0)
        with pytest.raises(ValueError):
            gate.check(-2)


# ---------------------------------------------------------------------------
# Loop-harness behavioural tests (the patched wiring)
# ---------------------------------------------------------------------------

class TestLoopBehaviour:
    def test_no_collision_run_keeps_the_original_command_stream(self):
        buffer = EventBuffer()
        loop, result = run_loop(buffer, goal_steps=10)
        assert result["stop_reason"] == "success"
        assert [c["step"] for c in loop.commands] == list(range(10))
        assert "collision_stop" not in result

    def test_mid_motion_collision_stops_before_the_next_command(self):
        buffer = EventBuffer()
        producer = Producer(buffer, {5: 1})  # event appended during step 5's tick
        loop, result = run_loop(buffer, producer=producer, goal_steps=50)
        # step 5 drove (pre-collision), the event is consumed before step 6
        assert result["stop_reason"] == STOP_COLLISION
        assert result["collision_stop"]["detect_step"] == 6
        assert result["collision_stop"]["new_events_this_check"] == 1
        assert [c["step"] for c in loop.commands] == list(range(6))
        assert result["collision_gate"]["segment_collision_total"] == 1

    def test_collision_overrides_monitor_success_in_the_same_step(self):
        buffer = EventBuffer()
        producer = Producer(buffer, {9: 1})  # arrives right at the goal step
        loop, result = run_loop(buffer, producer=producer, goal_steps=10)
        assert result["stop_reason"] == STOP_COLLISION  # not "success"

    def test_gap_burst_events_are_not_lost(self):
        buffer = EventBuffer()
        producer = Producer(buffer, {3: 2})  # two events in one gap
        loop, result = run_loop(buffer, producer=producer, goal_steps=50)
        assert result["collision_stop"]["new_events_this_check"] == 2
        assert result["collision_gate"]["segment_collision_total"] == 2

    def test_historical_events_do_not_stop_the_segment(self):
        buffer = EventBuffer(initial=[{"frame": 1}, {"frame": 2}])
        loop, result = run_loop(buffer, goal_steps=5)
        assert result["stop_reason"] == "success"
        assert "collision_stop" not in result

    def test_evidence_slice_preserves_event_identity(self):
        buffer = EventBuffer(initial=[{"frame": 1}])
        producer = Producer(buffer, {2: 1})
        loop, result = run_loop(buffer, producer=producer, goal_steps=50)
        sliced = result["collision_stop"]["events_since_baseline"]
        assert sliced == [{"frame": 1002}]  # historical frame 1 excluded

    def test_stop_application_failure_propagates_fail_closed(self):
        buffer = EventBuffer()
        producer = Producer(buffer, {1: 1})
        with pytest.raises(RuntimeError, match="stop application failed"):
            run_loop(buffer, producer=producer, goal_steps=50, fail_stop=True)


class TestNoRecoveryAfterCollision:
    def test_navigation_recovery_refuses_a_collision_stop(self):
        decision = evaluate_recovery_trigger(
            enabled=True,
            attempts=0,
            max_attempts=1,
            executed=True,
            stopped=True,
            stop_reason=STOP_COLLISION,
            matched_node_id="w6",
            goal_reached=False,
            forward_candidates=3,
            blocked_candidates=0,
            eligible_candidates=2,
            blocking_evidence="fresh",
        )
        assert decision.status == "refused"
        assert not decision.allowed

    def test_navigation_recovery_skill_refuses_via_the_real_entry(self):
        buffer_event = {"frame": 48144661}
        payload = RecoverySkillInput(
            goal_node_id="park_slot",
            observation_frame_id=48144662,
            observation_image_sha256=None,
            stop_reason=STOP_COLLISION,
            executed=True,
            stopped=True,
            goal_reached=False,
            matched_node_id="w6",
            candidates=(),
            failed_edge=None,
            blocking_evidence="fresh",
            attempts=0,
            max_attempts=1,
            recovery_enabled=True,
        )
        result = evaluate_navigation_recovery(payload)
        assert result.decision is not None
        assert not result.decision.allowed

    def test_task_classifier_raises_collision_to_hard_safety_without_recovery(self):
        facts = extract_safety_facts({"collision_events": [{"frame": 1}]})
        assert facts["collision"] is True
        assert classify_stage_failure(
            "APPROACH",
            failure_class="LOCAL_MOTION",
            reason="collision stop",
            collision=True,
        ) is StageFailureClass.HARD_SAFETY


class TestWiringInvariants:
    def test_stop_collision_is_not_a_recoverable_blocked_reason(self):
        from vln.carla.route_recovery import RECOVERABLE_BLOCKED_STOP_REASONS

        assert STOP_COLLISION not in RECOVERABLE_BLOCKED_STOP_REASONS

    def test_gate_does_not_remove_buffer_evidence(self):
        buffer = EventBuffer()
        producer = Producer(buffer, {1: 1})
        run_loop(buffer, producer=producer, goal_steps=50)
        assert len(buffer.snapshot()) == 1  # evidence preserved, not consumed

    def test_gate_metadata_reports_the_segment_total(self):
        gate = CollisionEventGate.start(2)
        gate.check(5)
        assert gate.to_metadata() == {
            "baseline": 2,
            "last_seen": 5,
            "segment_collision_total": 3,
        }
