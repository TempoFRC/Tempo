import math

import pytest

from tempo import Alliance, Arrival, Composer, Control, PathFollower
from tempo._geometry import _Point, _Pose, as_speeds
from tempo._control_session import ControlSession
from tempo.tempo_auto import TempoAuto
from tempo.types import TempoException
from tempo._geometry import _Speeds

from .conftest import requires_native

START = _Pose(2, 5, 0)


class RecordingFollower(PathFollower):
    def __init__(self):
        self.initialized = 0
        self.resets = 0
        self.ended = []
        self.ticks = []

    def initialize(self, ctx):
        self.initialized += 1

    def reset(self, ctx):
        self.resets += 1

    def end(self, interrupted):
        self.ended.append(interrupted)

    def compute(self, ctx):
        self.ticks.append(ctx)
        return ctx.suggested


def control_and_instances():
    created = []

    def factory():
        follower = RecordingFollower()
        created.append(follower)
        return follower

    return Control.custom(factory=factory).then_filter(lambda cmd: cmd), created


def auto(control):
    return (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
            .control(control).to(_Point(6, 5)).to(_Point(8, 5))._new_runtime_for_testing())


@requires_native
def test_factory_is_lazy_and_isolated_per_leg_and_run(minimal_pack):
    control, created = control_and_instances()
    first, second = auto(control), auto(control)
    try:
        first.warm()
        second.warm()
        assert created == []
        first.tick(START, 10)
        first.tick(START, 10.02)
        second.tick(START, 20)
        assert len(created) == 2
        assert created[0].initialized == 1
        assert created[0].ticks[0].dt_s == 0
        assert created[0].ticks[1].dt_s == pytest.approx(.02)
        first._notify_segment_arrived_by_tolerance(10.02)
        assert created[0].ended == [False]
        first.tick(_Pose(6, 5, 0), 10.04)
        assert len(created) == 3
        first.cancel()
        first.cancel()
        assert created[2].ended == [True]
        assert created[1].ended == []
    finally:
        first.close()
        second.close()
    assert created[1].ended == [True]


@requires_native
def test_replan_and_rebase_reset_existing_controller(minimal_pack):
    control, created = control_and_instances()
    run = auto(control)
    try:
        run.tick(START, 0)
        run.tick(_Pose(2, 7, 0), .02)
        assert len(created) == 1
        assert created[0].resets == 1
        assert created[0].ticks[1].dt_s == 0
        run.tick(_Pose(2, 7, 0), 10)
        assert created[0].resets == 2
    finally:
        run.close()


def test_hold_suppresses_callbacks_and_resumption_resets():
    session = ControlSession()
    control, created = control_and_instances()
    reference = [3, 4, 1.2, 1, 2, .4, 0]
    suggested = _Speeds(2, 3, 4)
    assert session.compute(control, 0, START, 0, 0, suggested, reference, 0) == _Speeds.ZERO
    assert created == []
    session.compute(control, 0, START, .02, .02, suggested, reference, 1)
    assert session.compute(control, 0, START, .04, .04, suggested, reference, 0) == _Speeds.ZERO
    assert len(created[0].ticks) == 1
    assert session.compute(control, 0, START, .06, .06, suggested, reference, 2) == _Speeds(0, 0, 4)
    assert created[0].resets == 1
    assert created[0].ticks[1].setpoint_omega_rad_ps == .4
    session.end(True)
    session.end(True)
    assert created[0].ended == [True]


def test_a_core_stop_with_no_reference_is_sent_as_suggested():
    session = ControlSession()
    control, created = control_and_instances()
    reference = [3, 4, 1.2, 1, 2, .4, 0]
    suggested = _Speeds(2, 3, 4)
    session.compute(control, 0, START, 0, 0, suggested, reference, 1)
    assert session.compute(control, 0, START, .02, .02, suggested, reference, 3) == suggested
    assert len(created[0].ticks) == 1
    session.compute(control, 0, START, .04, .04, suggested, reference, 1)
    assert created[0].resets == 1
    session.end(True)


@requires_native
@pytest.mark.parametrize("failure", ["initialize", "compute", "nan", "end"])
def test_callback_failures_cancel_and_end_once(minimal_pack, failure):
    class Failing(RecordingFollower):
        def initialize(self, ctx):
            if failure == "initialize":
                raise ValueError("initialize failure")

        def compute(self, ctx):
            if failure == "compute":
                raise ValueError("compute failure")
            return _Speeds(math.nan, 0, 0)

        def end(self, interrupted):
            super().end(interrupted)
            if failure == "end":
                raise ValueError("end failure")

    follower = Failing()
    run = auto(Control.custom(follower))
    try:
        with pytest.raises(ValueError):
            run.tick(START, 0)
        # the failure is the reason; an end() that raises as the failure ends
        # the controller does not replace it, as Java's and C++'s twins keep it.
        assert run._fault_reason().startswith("custom controller failed: ValueError")
        assert run.is_complete(.02)
        assert as_speeds(run.tick(START, .02)) == _Speeds.ZERO
    finally:
        run.close()
    assert follower.ended == [True]


@requires_native
@pytest.mark.parametrize("trigger, interrupted", [("failure", True), ("cancel", True)])
def test_a_controller_end_that_raises_outside_a_tick_cancels_the_run_quietly(
        minimal_pack, trigger, interrupted):
    """a leg ended outside a tick, by a failure notification or a cancel, ends
    its custom controller there. An end() that raises cancels the run and
    latches "custom controller cleanup failed"; nothing reaches the caller.
    Java's ControlLifecycleTest and C++'s ControlTest run the same case."""
    class FailingEnd(RecordingFollower):
        def end(self, interrupted):
            super().end(interrupted)
            raise ValueError("cleanup failed")

    follower = FailingEnd()
    run = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
           .control(Control.custom(follower)).to(_Point(6, 5))._new_runtime_for_testing())
    try:
        run.tick(START, 0)
        assert follower.initialized == 1
        if trigger == "failure":
            run._notify_segment_failed(.02)
        else:
            run.cancel()
        assert follower.ended == [interrupted]
        reason = run._fault_reason()
        assert reason is not None and reason.startswith("custom controller cleanup failed")
        assert "cleanup failed" in reason[len("custom controller cleanup failed"):]
        assert run.is_complete(.02)
        assert as_speeds(run.tick(START, .04)) == _Speeds.ZERO
    finally:
        run.close()
    assert follower.ended == [interrupted]


@requires_native
@pytest.mark.parametrize("ends", ("as the wrapper reports the arrival", "on the core's own tick"))
def test_a_controller_end_that_raises_after_the_last_leg_arrived_keeps_the_run(
        minimal_pack, ends):
    """the last leg has arrived, so the run ends done, with the reason latched
    and nothing raised, wherever its controller's end() ran."""
    class FailingEnd(RecordingFollower):
        def end(self, interrupted):
            super().end(interrupted)
            raise ValueError("cleanup failed")

    follower = FailingEnd()
    run = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
           .control(Control.custom(follower)).to(_Point(6, 5))._new_runtime_for_testing())
    try:
        run.tick(START, 0)
        if ends == "on the core's own tick":
            from tempo._native import _lib
            native = run._native_rt
            _lib.tempo_auto_notify_arrived(native._ptr, .02)
            native._invalidate()
            run.tick(_Pose(6, 5, 0), .04)
        else:
            run._notify_segment_arrived_by_tolerance(.02)
        assert follower.ended == [False]
        assert run._fault_reason().startswith("custom controller cleanup failed")
        assert run._fault_after_last_leg()
        run.tick(_Pose(6, 5, 0), .06)
        assert run.phase is TempoAuto.Phase.DONE
    finally:
        run.close()


@requires_native
@pytest.mark.parametrize("ended_by", ("a failure notification", "the core's give-up tick"))
def test_a_controller_end_that_raises_ahead_of_a_wait_stops_the_run(minimal_pack, ended_by):
    """a leg that ends ahead of a pause leaves the core WAITING with its index
    on the next leg, which has not driven. An end() that raises there is a
    fault, also when that next leg is the route's last."""
    seen = []

    class FailingEnd(RecordingFollower):
        def end(self, interrupted):
            super().end(interrupted)
            seen.append((run.phase, run._current_segment))
            raise ValueError("cleanup failed")

    run = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
           .control(Control.custom(FailingEnd())).to(_Point(6, 5)).give_up_after(0.1)
           .arrival(Arrival.pause(1.5)).to(_Point(8, 5))._new_runtime_for_testing())
    try:
        run.tick(START, 0)
        if ended_by == "a failure notification":
            run._notify_segment_failed(.02)
            assert run._fault_reason().startswith("custom controller cleanup failed")
            assert run.phase is TempoAuto.Phase.CANCELLED
        else:
            with pytest.raises(ValueError):
                run.tick(START, .2)
            assert run._fault_reason().startswith("custom controller failed")
        assert seen == [(TempoAuto.Phase.WAITING, 1)]
        assert not run._fault_after_last_leg()
    finally:
        run.close()


@requires_native
def test_a_tick_refused_during_a_wait_names_no_driving_leg(minimal_pack):
    """the leg before the wait has arrived, and the core's index is on the leg
    after it, which has not driven."""
    run = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
           .to(_Point(6, 5)).arrival(Arrival.pause(1.5)).to(_Point(8, 5))
           ._new_runtime_for_testing())
    native = live = None
    try:
        pose, now = START, 0.0
        while run.phase is not TempoAuto.Phase.WAITING and now < 20.0:
            speeds = as_speeds(run.tick(pose, now))
            if run._arrived_by_tolerance(pose, 0.05, 0.05):
                run._notify_segment_arrived_by_tolerance(now)
            pose = _Pose(pose.x + speeds.vx * .02, pose.y + speeds.vy * .02,
                         pose.rotation().radians() + speeds.omega * .02)
            now += .02
        assert (run.phase, run._current_segment) == (TempoAuto.Phase.WAITING, 1)
        native = run._native_rt
        live = native._ptr
        native._ptr = 0
        with pytest.raises(TempoException):
            run.tick(pose, now)
        assert run._faulted_leg() == -1
    finally:
        if native is not None:
            native._ptr = live
        run.close()


@requires_native
@pytest.mark.parametrize("case", [
    "driving, end raises", "driving", "finished", "finished, end raised on arrival"])
def test_close_ends_the_driving_legs_controller_quietly(minimal_pack, case):
    """closing ends the driving leg's custom controller. An end() that raises
    there reaches nobody: the run is cancelled, the phase reads CANCELLED and
    the reason stays readable after the close. A close that ends no controller
    that raises leaves the phase the run had, finished or not. Java's
    ControlLifecycleTest runs the same cases; C++ closes a run only by
    destroying it, and its ControlTest checks what that leaves observable."""
    end_raises = case.endswith("raises") or case.endswith("on arrival")

    class Follower(RecordingFollower):
        def end(self, interrupted):
            super().end(interrupted)
            if end_raises:
                raise ValueError("cleanup failed")

    follower = Follower()
    run = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
           .control(Control.custom(follower)).to(_Point(6, 5))._new_runtime_for_testing())
    run.tick(START, 0)
    assert follower.initialized == 1
    if case.startswith("finished"):
        run._notify_segment_arrived_by_tolerance(.02)
        run.tick(_Pose(6, 5, 0), .04)
        assert follower.ended == [False]
    before = run.phase
    run.close()

    reason = run._fault_reason()
    if end_raises:
        assert reason is not None and reason.startswith("custom controller cleanup failed")
    else:
        assert reason is None
    if case == "driving, end raises":
        assert before is TempoAuto.Phase.DRIVING
        assert run.phase is TempoAuto.Phase.CANCELLED
        assert run.is_complete(.02)
    else:
        assert run.phase is before
    if case == "driving":
        assert run.phase is TempoAuto.Phase.DRIVING
    if case.startswith("finished"):
        assert run.phase is TempoAuto.Phase.DONE
    assert follower.ended == ([False] if case.startswith("finished") else [True])


@requires_native
def test_reactive_heading_reaches_custom_controller(minimal_pack):
    follower = RecordingFollower()
    run = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
           .to(_Point(6, 5)).aim_target(lambda: 1.2)
           .control(Control.custom(follower))._new_runtime_for_testing())
    try:
        # the aim turns the setpoint from the planned heading onto its own within
        # the robot's angular acceleration limit, never past it
        for i in range(100):
            run.tick(START, i * 0.02)
        previous = 0.0
        for tick in follower.ticks:
            heading = tick.setpoint_pose.rotation().radians()
            assert previous - 1e-12 <= heading <= 1.2 + 1e-9, heading
            previous = heading
        assert previous == pytest.approx(1.2, abs=1e-9)
        assert follower.ticks[-1].setpoint_omega_rad_ps == pytest.approx(0.0, abs=1e-9)
    finally:
        run.close()


@requires_native
@pytest.mark.parametrize("in_initialize", [False, True])
def test_callback_cancellation_cannot_return_stale_output(minimal_pack, in_initialize):
    class Cancelling(RecordingFollower):
        def initialize(self, ctx):
            if in_initialize:
                run.cancel()

        def compute(self, ctx):
            run.cancel()
            return _Speeds(5, 0, 0)

    follower = Cancelling()
    run = auto(Control.custom(follower))
    try:
        assert as_speeds(run.tick(START, 0)) == _Speeds.ZERO
        assert run.is_complete(0)
    finally:
        run.close()
    assert follower.ended == [True]


@requires_native
@pytest.mark.parametrize("filtered", [False, True])
@pytest.mark.parametrize("end_raises", [False, True])
def test_factory_cancellation_disposes_without_starting_controller(
        minimal_pack, filtered, end_raises):
    class Acquired(RecordingFollower):
        def compute(self, ctx):
            self.ticks.append(ctx)
            return _Speeds(5, 1, 2)

        def end(self, interrupted):
            super().end(interrupted)
            run.cancel()
            if end_raises:
                raise ValueError("acquired cleanup failure")

    follower = Acquired()
    factory_calls = []
    filter_calls = []

    def factory():
        factory_calls.append(True)
        run.cancel()
        return follower

    def output_filter(cmd):
        filter_calls.append(cmd)
        return cmd

    control = Control.custom(factory=factory)
    if filtered:
        control = control.then_filter(output_filter)
    run = auto(control)
    try:
        if end_raises:
            with pytest.raises(ValueError, match="acquired cleanup failure"):
                run.tick(START, 0)
        else:
            assert as_speeds(run.tick(START, 0)) == _Speeds.ZERO
        assert run.is_complete(0)
        assert follower.initialized == 0
        assert follower.resets == 0
        assert follower.ticks == []
        assert follower.ended == [True]
        assert filter_calls == []
        assert as_speeds(run.tick(START, .02)) == _Speeds.ZERO
        run.cancel()
    finally:
        run.close()
    assert factory_calls == [True]
    assert follower.ended == [True]


@pytest.mark.parametrize("interrupted", [False, True])
def test_session_can_restart_after_factory_acquisition_is_ended(interrupted):
    session = ControlSession()
    created = []

    def factory():
        follower = RecordingFollower()
        created.append(follower)
        if len(created) == 1:
            session.end(interrupted)
        return follower

    control = Control.custom(factory=factory)
    reference = [3, 4, 1.2, 1, 2, .4, 0]
    suggested = _Speeds(2, 3, 4)
    session.end(True)
    assert session.compute(control, 0, START, 0, 0, suggested, reference, 1) == _Speeds.ZERO
    assert created[0].initialized == 0
    assert created[0].ticks == []
    assert created[0].ended == [True]
    assert session.leg == -1
    assert session.compute(control, 0, START, .02, .02, suggested, reference, 1) == suggested
    assert len(created) == 2
    assert created[1].initialized == 1
    assert created[1].ticks[0].dt_s == 0
    session.end(False)
    session.end(True)
    assert created[0].ended == [True]
    assert created[1].ended == [False]


@requires_native
def test_invalid_factory_result_cancels_the_run(minimal_pack):
    run = auto(Control.custom(factory=lambda: None))
    try:
        with pytest.raises(TypeError, match="factory"):
            run.tick(START, 0)
        assert run.is_complete(0)
        assert as_speeds(run.tick(START, .02)) == _Speeds.ZERO
    finally:
        run.close()


@requires_native
@pytest.mark.parametrize("end_raises", [False, True])
def test_native_failure_ends_active_controller_before_raising(
        minimal_pack, monkeypatch, end_raises):
    """the core refusing a tick ends the controller; an end() that raises
    there leaves the refusal as the run's reason, as Java's
    nativeFailureEndsTheActiveControllerImmediately and C++'s
    NativeFailureEndsActiveControllerImmediately check."""
    from tempo import _native_auto

    class Follower(RecordingFollower):
        def end(self, interrupted):
            super().end(interrupted)
            if end_raises:
                raise ValueError("cleanup failed")

    follower = Follower()
    run = auto(Control.custom(follower))
    try:
        run.tick(START, 0)
        with monkeypatch.context() as patch:
            patch.setattr(_native_auto._lib_bare, "tempo_auto_tick_status", lambda *args: -1)
            patch.setattr(_native_auto, "last_error", lambda: "native failure")
            with pytest.raises(TempoException, match="native failure"):
                run.tick(START, .02)
        assert run._fault_reason() == "tempo_auto_tick_status failed: native failure"
        assert follower.ended == [True]
        assert run.is_complete(.04)
        assert as_speeds(run.tick(START, .04)) == _Speeds.ZERO
    finally:
        run.close()
    assert follower.ended == [True]


@requires_native
def test_a_raising_end_when_ends_active_controller_before_it_reaches_the_caller(minimal_pack):
    """an end_when that raises in a direct tick ends the active controller,
    interrupted, before the exception reaches the caller, as Java's and C++'s
    runtimes end theirs. What the end hook recorded is read inside the except,
    so an end on a later tick or at close does not satisfy it."""
    follower = RecordingFollower()
    broken = RuntimeError("beam break read failed")
    raise_next = [False]

    def end_when():
        if raise_next[0]:
            raise_next[0] = False
            raise broken
        return False

    run = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
           .control(Control.custom(follower)).to(_Point(6, 5)).end_when(end_when)
           ._new_runtime_for_testing())
    try:
        run.tick(START, 0)
        run.tick(START, .02)
        assert follower.ticks, "the controller must be driving before end_when raises"
        assert follower.ended == []

        raise_next[0] = True
        ended_at_raise = None
        try:
            run.tick(START, .04)
        except RuntimeError as raised:
            assert raised is broken
            ended_at_raise = list(follower.ended)
        assert ended_at_raise == [True]
        assert not run._is_tick_fault(broken)
        computed_at_raise = len(follower.ticks)
        assert as_speeds(run.tick(START, .06)) == _Speeds.ZERO
        assert len(follower.ticks) == computed_at_raise
    finally:
        run.close()
    assert follower.ended == [True]
