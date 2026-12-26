"""what a route command hands the logging consumers ``TempoLogging``
installed: nothing without them, the per-loop items every loop, the path only
when the core's plan key says another plan stands, the core's events as they
happen, and the state when it changes. Mirrors the Java ``RouteLoggingTest``."""

from __future__ import annotations

import array

import ctypes
import math

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it
# at module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import commands2  # type: ignore[import]

from tempo import Alliance, Arrival, Composer, GamePack, Setlist, Tempo
from tempo._geometry import _Point, _Pose
from tempo._native_auto import _LOG_FRAME_LEN
from tempo.logging import TempoGiveUp, TempoLogging, TempoReplan, TempoState, TempoZone
from tempo.wpi import _route_log, _warm_selection
from tempo.wpi.setlist import _connected_for_testing

from ._setlist_harness import SetlistHarness, _field_config, _native_available
from ._robotpy import call  # noqa: E402

_PILLAR_PACK = """
[meta]
name = "RouteLogging"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[[field.obstacles]]
id = "pillar"
type = "rectangle"
minM = [9.0, 1.0]
maxM = [10.0, 2.0]
alliance = "neutral"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"""

START = _Pose(2.0, 10.0, 0.0)


@pytest.fixture
def harness(monkeypatch):
    """the Setlist harness on a 20 x 20 m pack with one obstacle."""
    if not _native_available():
        pytest.skip("libtempo_core not built; run: cd rust && cargo build --release")
    config = _field_config()
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.BLUE)
    with GamePack.from_toml(_PILLAR_PACK) as pack:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
        monkeypatch.setattr(Tempo, "_active_pack", pack)
        monkeypatch.setattr(Tempo, "_active_config", config)
        running = SetlistHarness()
        _warm_selection._reset_for_testing()
        try:
            yield running
        finally:
            running.close()


def _command(harness, route, policy="force_reset"):
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    command = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        route._new_runtime_for_testing, policy, _clock=lambda: harness.t,
        _scheduler=harness.scheduler)
    call(command, "setName", "Rig")
    return command


def _straight():
    return Composer.start_at(START).origin_alliance(Alliance.NEUTRAL).to(_Point(16.0, 10.0))


def _loops(harness, command, n):
    for _ in range(n):
        command.execute()
        harness.advance()


def test_with_nothing_applied_no_consumer_runs_and_the_core_logs_nothing(harness):
    seen = []
    TempoLogging.pose(seen.append).apply()
    TempoLogging.off()
    harness.place(START)
    command = _command(harness, _straight())
    command.initialize()
    try:
        _loops(harness, command, 30)
        assert seen == []
        assert command._route_log is None
        assert command._auto._native_rt.read_log(
            0.0, (ctypes.c_double * _LOG_FRAME_LEN)(), None, 0, None, 0) == 0
    finally:
        command.end(True)


def test_a_short_frame_buffer_is_filled_only_to_its_own_length(harness):
    TempoLogging.pose(lambda pose: None).apply()
    harness.place(START)
    command = _command(harness, _straight())
    command.initialize()
    try:
        _loops(harness, command, 3)
        backing = (ctypes.c_double * _LOG_FRAME_LEN)(*([-7.0] * _LOG_FRAME_LEN))
        short = (ctypes.c_double * (_LOG_FRAME_LEN - 1)).from_buffer(backing)
        command._auto._native_rt.read_log(harness.t, short, None, 0, None, 0)
        assert backing[_LOG_FRAME_LEN - 1] == -7.0
    finally:
        command.end(True)
        TempoLogging.off()


def test_per_loop_items_arrive_every_loop_and_the_path_only_when_the_plan_changes(harness):
    poses, planned, speeds, paths = [], [], [], []
    (TempoLogging.pose(poses.append).planned_pose(planned.append)
     .speeds(speeds.append).path(paths.append).apply())
    harness.place(START)
    command = _command(harness, _straight())
    command.initialize()
    try:
        _loops(harness, command, 60)
        assert len(poses) == 60
        assert len(speeds) == 60
        assert len(planned) >= 55, "the planned pose arrives while the leg drives"
        assert len(paths) == 1, "one path while one plan stands"
        assert len(paths[0]) == _route_log.PATH_SAMPLES
        assert paths[0][0].x == pytest.approx(START.x_m, abs=1e-9)
    finally:
        command.end(True)
    harness.place(START)
    command.initialize()
    try:
        _loops(harness, command, 1)
        assert len(paths) == 1, "a run's first loop starts its first leg and hands over no path"
        _loops(harness, command, 1)
        assert len(paths) == 2, "the path built for the run before is handed over at once"
    finally:
        command.end(True)


def test_a_loop_held_before_the_plan_drives_hands_over_zero_planned_speeds(harness):
    """a run whose first loop holds the robot at rest before its plan drives
    hands the consumer zero planned speeds there, so a dashboard key never
    shows the speeds of the run cancelled before it while the state already
    names the new run."""
    from tempo import TempoAuto
    planned, states = [], []
    TempoLogging.planned_speeds(planned.append).state(states.append).apply()
    harness.place(START)
    cancelled = _command(harness, _straight())
    cancelled.initialize()
    _loops(harness, cancelled, 60)
    cancelled.end(True)
    last = planned[-1]
    assert math.hypot(last.vx, last.vy) > 1.0, "the cancelled run was planned at speed"

    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(16.0, 10.0)).run_before(lambda: None))
    harness.place(START)
    command = _command(harness, route)
    command.initialize()
    try:
        heard = len(planned)
        _loops(harness, command, 1)
        assert states[-1].phase is TempoAuto.Phase.PRE_BLOCKING
        assert len(planned) == heard + 1, "the held loop hands planned speeds over"
        speeds = planned[-1]
        assert (speeds.vx, speeds.vy, speeds.omega) == (0.0, 0.0, 0.0)
        for i in range(30):
            heard = len(planned)
            _loops(harness, command, 1)
            assert len(planned) == heard + 1, "planned speeds arrive every loop"
            if states[-1].phase is TempoAuto.Phase.PRE_BLOCKING:
                speeds = planned[-1]
                assert (speeds.vx, speeds.vy, speeds.omega) == (0.0, 0.0, 0.0), i
    finally:
        command.end(True)


def test_a_leg_that_ends_reports_its_arrival_and_the_state_follows_the_phases(harness):
    arrivals, states = [], []
    TempoLogging.arrivals(arrivals.append).state(states.append).apply()
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(6.0, 10.0)).to(_Point(6.0, 13.0)))
    harness.place(START)
    command = _command(harness, route)
    assert harness.run(command)
    assert arrivals
    last = arrivals[-1]
    assert last.leg == 1
    assert last.reached, last
    assert last.translation_error_m < 0.05, last
    from tempo import TempoAuto
    assert states[0] == TempoState("Rig", 0, 0, TempoAuto.Phase.DRIVING)
    assert any(s.waypoint == 1 for s in states)
    for before, after in zip(states, states[1:]):
        assert before != after, "a state is handed over once"


def test_a_route_interrupted_mid_leg_ends_its_state_cancelled(harness):
    from tempo import TempoAuto
    states = []
    TempoLogging.state(states.append).apply()
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL).to(_Point(14.0, 10.0))
    harness.place(START)
    command = _command(harness, route)
    command.initialize()
    _loops(harness, command, 20)
    assert states[-1].phase is TempoAuto.Phase.DRIVING
    command.end(True)
    assert states[-1] == TempoState("Rig", 0, 0, TempoAuto.Phase.CANCELLED)
    heard = len(states)
    command.end(True)
    assert len(states) == heard, "a cancel is handed over once"


def test_a_route_that_finishes_ends_its_state_done_not_cancelled(harness):
    from tempo import TempoAuto
    states = []
    TempoLogging.state(states.append).apply()
    route = Composer.start_at(START).origin_alliance(Alliance.NEUTRAL).to(_Point(6.0, 10.0))
    harness.place(START)
    command = _command(harness, route)
    assert harness.run(command)
    command.end(False)
    assert states[-1].phase is TempoAuto.Phase.DONE


def test_a_leg_that_runs_out_of_time_gives_up(harness):
    give_ups = []
    TempoLogging.give_ups(give_ups.append).apply()
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(16.0, 10.0)).give_up_after(0.5))
    harness.place(START)
    command = _command(harness, route)
    assert harness.run(command)
    assert len(give_ups) == 1
    assert give_ups[0].cause is TempoGiveUp.Cause.TIMEOUT
    assert give_ups[0].pose is not None


def test_a_started_hook_is_a_command_event(harness):
    events = []
    TempoLogging.commands(events.append).apply()
    after = commands2.InstantCommand()
    call(after, "setName", "Score")
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(6.0, 10.0)).run_after(after))
    harness.place(START)
    assert harness.run(_command(harness, route))
    assert [(e.name, e.leg) for e in events] == [("Score", 0)]


def test_the_zones_are_the_legs_and_arrive_once_a_leg(harness):
    zones = []
    TempoLogging.zones(zones.append).apply()
    harness.place(START)
    command = _command(harness, _straight())
    command.initialize()
    try:
        _loops(harness, command, 20)
        assert len(zones) == 1
        (pillar,) = zones[0]
        assert pillar.kind is TempoZone.Kind.OBSTACLE
        assert pillar.name == "pillar"
        assert len(pillar.outline) == 4
        assert pillar.outline[0].x == 9.0
    finally:
        command.end(True)


def test_zones_and_paths_read_again_hand_over_what_was_built(harness):
    from tempo.wpi import _route_log
    zones, paths = [], []
    TempoLogging.zones(zones.append).path(paths.append).apply()
    harness.place(START)
    for _ in range(2):
        command = _command(harness, _straight())
        command.initialize()
        try:
            _loops(harness, command, 5)
        finally:
            command.end(True)
    assert len(zones) == 2 and len(paths) >= 2
    # each run hands over its own list, of the zones and poses built once
    assert zones[0] is not zones[1]
    assert all(a is b for a, b in zip(zones[0], zones[1]))
    assert paths[0] is not paths[-1]
    assert _route_log._built_zones[1] is not None


def test_a_preview_builds_the_first_path_and_zones_ahead(harness):
    from tempo.wpi import _route_log

    path = array.array("d", [0.0, 0.0, 0.0, 1.0, 0.5, 0.25]).tobytes()

    class Warmed:
        def _planned_pose_bytes(self, count):
            return path

        def _log_zones_raw(self):
            # one zone: its kind, its corner count and its corners, then its name
            points = array.array("d", [0.0, 3.0, 9.0, 1.0, 10.0, 1.0, 10.0, 2.0])
            return (1, points.tobytes(), b"pillar")

    TempoLogging.zones(lambda value: None).path(lambda value: None).apply()
    _route_log.preview(Warmed())
    poses = _route_log._built_path[1]
    assert len(poses) == 2
    assert _route_log._path_from(bytes(path)) is poses
    (pillar,) = _route_log._built_zones[1]
    assert pillar.name == "pillar" and len(pillar.outline) == 3
    TempoLogging.off()
    _route_log._reset_for_testing()


def test_error_and_timing_arrive_each_loop_while_driving(harness):
    errors, timings = [], []
    TempoLogging.error(errors.append).timing(timings.append).apply()
    harness.place(START)
    command = _command(harness, _straight())
    command.initialize()
    try:
        _loops(harness, command, 30)
        assert len(errors) >= 25
        assert len(timings) == 30
        last = timings[-1]
        assert 0 < last.core_tick_s < 1, last
        assert last.route_tick_s >= last.core_tick_s, last
    finally:
        command.end(True)


def test_everything_writes_the_documented_keys_and_except_leaves_items_out(harness):
    seen = {}
    timings = []
    (TempoLogging.everything("Auto/Tempo", seen.__setitem__).except_(TempoLogging.TIMING)
     .timing(timings.append).apply())
    harness.place(START)
    command = _command(harness, _straight())
    command.initialize()
    try:
        _loops(harness, command, 30)
        for key in ("Auto/Tempo/Pose", "Auto/Tempo/PlannedPose", "Auto/Tempo/Path",
                    "Auto/Tempo/Target", "Auto/Tempo/Error/X", "Auto/Tempo/Error/Rotation",
                    "Auto/Tempo/Speeds/Vx", "Auto/Tempo/PlannedSpeeds/Omega",
                    "Auto/Tempo/State/Auto", "Auto/Tempo/State/Phase",
                    "Auto/Tempo/Zones/Count", "Auto/Tempo/Zones/0"):
            assert key in seen, key
        assert not any(key.startswith("Auto/Tempo/Timing/") for key in seen)
        assert len(timings) == 30, "a consumer added on top still runs"
        assert seen["Auto/Tempo/State/Phase"] == "driving"
        assert seen["Auto/Tempo/Zones/Names"] == "obstacle:pillar"
        assert len(seen["Auto/Tempo/Zones/0"]) == 5, "the outline is closed"
    finally:
        command.end(True)


def test_a_shove_replans_and_says_why(harness):
    replans = []
    TempoLogging.replans(replans.append).apply()
    harness.place(START)
    command = _command(harness, _straight())
    command.initialize()
    try:
        for _ in range(1000):
            command.execute()
            harness.advance()
            if replans:
                break
            pose = harness.pose()
            if pose.x_m > 7.0 and pose.y_m < 10.3:
                # over the 0.25 m drift threshold, under the 0.75 m jump
                harness.place(_Pose(pose.x_m, pose.y_m + 0.6, pose.heading_rad))
        assert replans, "the shove must replan"
        replan = replans[0]
        assert replan.leg == 0
        assert replan.installed
        assert replan.reason in (TempoReplan.Reason.OFF_PATH,
                                 TempoReplan.Reason.BEHIND_SCHEDULE,
                                 TempoReplan.Reason.RELOCALIZED), replan
    finally:
        command.end(True)


def test_a_connecting_drive_and_each_routes_step_are_logged(harness):
    connects, states = [], []
    TempoLogging.connects(connects.append).state(states.append).apply()
    auto = (Setlist.named("connect")
            .drive(Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True).to(_Point(4, 2)))
            .drive(Composer.start_at(_Pose(4, 4, 0)).reset_odometry(True).to(_Point(6, 4))))
    compiled = harness.run_steps(auto)
    assert _connected_for_testing(compiled[2][1])
    assert len(connects) == 1
    assert connects[0].step == 1
    assert connects[0].to_pose.x == pytest.approx(4.0)
    assert connects[0].to_pose.y == pytest.approx(4.0)
    assert {s.auto for s in states} == {"connect"}
    assert {s.step for s in states} == {0, 1}


def test_the_pre_plan_consumer_hears_each_change_once_until_the_auto_is_ready(harness):
    heard = []
    TempoLogging.pre_plan(heard.append).apply()
    route = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
             .reset_odometry(True).arrival(Arrival.STOP)
             .to(_Point(6.0, 2.0)).to(_Point(6.0, 6.0)).to(_Point(2.0, 6.0)))
    command = _command(harness, route, "authored")
    call(command, "setName", "Three legs")
    command.warmup()
    command._settle_warmup_for_testing()
    for _ in range(5):
        command.warmup()
    assert heard
    from tempo.logging import TempoPrePlan
    assert heard[-1] == TempoPrePlan("Three legs", True, 3, 3)
    for before, after in zip(heard, heard[1:]):
        assert before != after, "each change is heard once"


def _corner_route(y):
    """a route whose second leg, planned on its own for its other limits,
    turns back on the first, a corner it cannot carry speed through, and whose
    limits exceed Speed.FULL: a core warning and a line the binding prints."""
    return (Composer.start_at(_Pose(2.0, y, 0.0)).origin_alliance(Alliance.NEUTRAL)
            .limits(100, 100, 100).to(_Point(6.0, y)).arrival(Arrival.through(0.8))
            .limits(90, 90, 2.0).to(_Point(2.5, y)))


def _run_corner(harness, y):
    harness.place(_Pose(2.0, y, 0.0))
    command = _command(harness, _corner_route(y))
    command.initialize()
    try:
        _loops(harness, command, 5)
    finally:
        command.end(True)


def test_a_silenced_warning_prints_nothing_and_its_event_still_arrives(harness, capsys):
    from tempo import _console
    from tempo.logging import TempoWarning

    warnings = []
    TempoLogging.warnings(warnings.append).apply()
    TempoLogging.silence(TempoWarning.Code.ARRIVAL, True)
    TempoLogging.silence_console(True)
    try:
        assert _console.core_settings() == {"quiet": True, "silenced": ["planWait", "arrival"]}
        capsys.readouterr()
        _run_corner(harness, 5.0)
        console = capsys.readouterr()
        assert any(w.code is TempoWarning.Code.ARRIVAL
                   and "carries no speed into leg 2" in w.message for w in warnings), warnings
        assert "[Tempo]" not in console.err + console.out, console
    finally:
        TempoLogging.silence_console(False)
        TempoLogging.silence(TempoWarning.Code.ARRIVAL, False)
        TempoLogging.off()
    assert _console.core_settings() == {"quiet": False, "silenced": ["planWait"]}
    _run_corner(harness, 12.0)
    assert "asks for more than this drivetrain's Speed.FULL" in capsys.readouterr().err


def _queued_warnings(auto, now_s):
    """the text of the warnings the core has queued for ``auto`` at ``now_s``."""
    from tempo._native_auto import LOG_EVENT_LEN

    events = (ctypes.c_double * (16 * LOG_EVENT_LEN))()
    text = ctypes.create_string_buffer(4096)
    auto._read_log(now_s, None, events, 16, text, len(text))
    return text.raw.decode("utf-8", "replace")


def test_a_live_start_holds_the_first_corners_advice_until_the_route_ticks(harness):
    """a route with no start pose, pre-planned from where the robot is parked,
    whose first leg gives up after a time and so ends its own plan: the corner
    at that leg's end turns 180 degrees from the parked pose, a start a
    Setlist's later route never drives from. The core says nothing of it until
    the route's first tick, and says it then, where the route does start from
    that pose. The same route from an authored start says it as it is built.
    Mirrors the Java ``aLiveStartHoldsTheFirstCornersAdviceUntilTheRouteTicks``."""

    warnings_bit = 1 << 13
    parked = _Pose(6.0, 14.0, math.pi)
    live = (Tempo.to(_Point(3.0, 14.0)).give_up_after(2.0)
            .to(_Point(5.5, 14.0)))._new_runtime_for_testing()
    try:
        assert live._awaits_live_start()
        live._start_from(parked)
        live._set_log_mask(warnings_bit)
        live._warm_step()
        assert "carries no speed" not in _queued_warnings(live, 0.0)
        live._tick(parked, 0.0)
        assert "carries no speed into leg 2" in _queued_warnings(live, 0.0)
    finally:
        live.close()

    fixed = (Composer.start_at(parked).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(3.0, 14.0)).give_up_after(2.0)
             .to(_Point(5.5, 14.0)))._new_runtime_for_testing()
    try:
        fixed._set_log_mask(warnings_bit)
        fixed._warm_step()
        assert "carries no speed into leg 2" in _queued_warnings(fixed, 0.0)
    finally:
        fixed.close()


def test_a_path_consumer_that_cancels_the_route_is_logged_in_that_loops_state(harness):
    """the state a loop logs is the route's phase after the path consumer ran:
    a consumer is robot code, and one that cancels the route moves it."""
    from tempo import TempoAuto

    states, paths = [], []
    command = None

    def path(value):
        paths.append(value)
        command._auto.cancel()

    TempoLogging.path(path).state(states.append).apply()
    harness.place(START)
    command = _command(harness, _straight())
    command.initialize()
    try:
        for _ in range(10):
            if paths:
                break
            _loops(harness, command, 1)
        assert len(paths) == 1
        assert states[-1].phase is TempoAuto.Phase.CANCELLED, states
    finally:
        command.end(True)
        TempoLogging.off()


class _FrameAuto:
    """a route whose log reads come in pairs: the first writes ``first``, one
    arrival and says more is queued, the second writes ``second`` and no
    events, for comparing what two route logs write."""

    _current_segment = 0

    def __init__(self, first, second):
        from tempo import TempoAuto
        self.phase = TempoAuto.Phase.DRIVING
        self._frames = (first, second)
        self._reads = 0

    def _set_log_mask(self, mask):
        pass

    def _phase_and_segment(self):
        return self.phase, self._current_segment

    def _phase_segment_key(self):
        return self.phase, self._current_segment, 0

    def _log_reader(self, frame, events, event_cap, text, text_cap):
        return lambda now_s: self._read_log(now_s, frame, events, event_cap, text, text_cap)

    def _read_log(self, now_s, frame, events, event_cap, text, text_cap):
        which = self._reads % 2
        self._reads += 1
        for i, value in enumerate(self._frames[which]):
            frame[i] = value
        if which:
            return 0
        for i, value in enumerate((3.0, 0.0, 1.0, 0.05, 0.01)):
            events[i] = value
        return 1


def _written(value):
    """a sink value in a form that compares NaN and -0.0 exactly."""
    if isinstance(value, float):
        return ("float", repr(value))
    if hasattr(value, "rotation"):
        return ("pose", repr((value.x, value.y, value.rotation().radians())))
    return (type(value).__name__, value)


def test_a_sink_alone_writes_from_the_frame_what_the_wpilib_objects_would_write():
    """the per-loop items a sink alone consumes are written to it by the route
    log, the numbers straight from the frame, and the keys, order and values
    are those the same sink writes when it is handed the WPILib objects and
    records: a rotation past pi, NaN, -0.0 and a target with no heading
    included."""
    from tempo._wpi_compat import wpimath_type

    nan = float("nan")
    frame = [0.0,
             1.0, 1.5, -0.0, 4.0,
             1.0, 3.0, 2.0, nan,
             1.0, 0.1 + 0.2, -0.0, 7.5,
             1.0, nan, -0.0, 1e308,
             0.00125, 3.0, 0.04, 0.0]
    frame[0] = 1.0
    second = list(frame)
    second[0], second[17], second[18], second[19] = 0.0, 0.0025, 1.0, 0.06
    commanded = wpimath_type("ChassisSpeeds")(0.3, -0.0, 2.5)
    pose = wpimath_type("Pose2d")(1.0, 2.0, wpimath_type("Rotation2d")(-3.5))
    left_out = (TempoLogging.PATH, TempoLogging.ZONES)
    runs = []
    try:
        for direct in (True, False):
            writes = []
            (TempoLogging.everything("Auto/Tempo", lambda k, v, w=writes: w.append((k, v)))
             .except_(*left_out).apply())
            auto = _FrameAuto(frame, second)
            log = _route_log.RouteLog.begin(auto, "Rig", 0)
            sinks = ("_pose_sink", "_planned_pose_sink", "_target_sink", "_error_sink",
                     "_speeds_sink", "_planned_speeds_sink", "_timing_sink")
            for name in sinks:
                if direct:
                    assert getattr(log, name) is not None, name
                else:
                    setattr(log, name, None)
            for loop in range(2):
                log.tick(auto, pose, commanded, 0.02 * loop, 0.002)
            runs.append([(key, _written(value)) for key, value in writes])
    finally:
        TempoLogging.off()
    assert runs[0] == runs[1]
    keys = [key for key, _ in runs[0]]
    assert keys.index("Auto/Tempo/Error/X") < keys.index("Auto/Tempo/Error/Rotation")
    assert "Auto/Tempo/Timing/DroppedEvents" in keys
    assert "Auto/Tempo/Arrivals/Count" in keys
    assert dict(runs[0])["Auto/Tempo/Timing/CoreTick"] == ("float", "0.0025"), \
        "the timing is the last read's"
    assert "Auto/Tempo/PlannedSpeeds/Omega" in keys
