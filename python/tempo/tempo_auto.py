"""
TempoAuto: a finalized auto routine, produced by Composer.build().

the sequencing itself lives in the Rust core (``tempo_auto_*``): this class
lowers the route to the core's serialized form, holds the handle, and resolves
the things that cannot cross the boundary: command objects, robot-side
predicates and suppliers, and the mirrored view of the route the WPILib adapter
asks about. It owns no phase state of its own beyond the snapshot it keeps so a
finished run can still answer questions after its handle is closed.

Phase model per segment:
  PRE_BLOCKING  -> wrapper starts runBefore commands and waits;
                   tick returns zero speeds; wrapper calls notify_blocking_done()
  DRIVING       -> tick drives the trajectory
  POST_BLOCKING -> wrapper starts runAfter commands and waits;
                   tick returns zero speeds; wrapper calls notify_blocking_done()
  WAITING       -> Junction.Wait duration; tick returns zero speeds until elapsed
  HANDED_OFF    -> the segment's arrive_with command drives; tick returns zero
                   and the wrapper sends the drivetrain nothing; wrapper calls
                   notify_handoff_done() when the command ends, which counts as
                   arriving
"""

from __future__ import annotations
from dataclasses import dataclass, replace
import enum
import math
import weakref
from typing import Any, Callable, List, Optional, TYPE_CHECKING

from .types import TempoException
from ._geometry import _Pose, _Point, _Speeds, as_pose, out_pose, out_pose_values, out_speeds
from .alliance import Alliance
from .config import _legs_under
from ._mirroring import Mirroring, _AllianceFrame, _resolve_alliance_frame
from ._core_math import hypot
from ._tree_slots import TreeSlotLayout

if TYPE_CHECKING:
    from wpimath.geometry import Pose2d  # type: ignore[import]
    from wpimath.kinematics import ChassisSpeeds  # type: ignore[import]

    from .composer import SegmentSpec
    from .avoid_zone import AvoidZone
    from .bias import Bias


def _unconfigured() -> RuntimeError:
    from ._route_config import unconfigured
    return unconfigured()


def _planning_keys(planning: tuple) -> dict:
    """the ``config`` keys a serialized route names ``(mode, wait)`` with."""
    mode, wait = planning
    keys: dict = {}
    if mode:
        keys["planningMode"] = "replay" if mode == 1 else "robot"
    if wait is not None:
        keys["planWaitS"] = wait
    return keys


def _at_levels(legs: List["SegmentSpec"], levels: tuple, config: Any) -> List["SegmentSpec"]:
    """``legs`` with each leg authored at a Speed given that level's limits
    under ``config``, a config handle (``_route_config``); ``legs`` itself
    where every leg already has them."""
    from .speed import _INDEX
    out = legs
    for i, level in enumerate(levels[:len(legs)]):
        if level is None:
            continue
        limits = config.speed(_INDEX[level])
        if limits != legs[i].constraints:
            if out is legs:
                out = list(legs)
            out[i] = replace(legs[i], constraints=limits)
    return out


# how far a pose may stand from one the core called settled, per axis and in
# heading, and still not be passed on, and how often a settled pose is passed
# on all the same (tests/fixtures/api/firstPlanSource.json, "settled")
SETTLED_WITHIN_M = 0.001
SETTLED_WITHIN_RAD = 0.001
SETTLED_EVERY_LOOPS = 50
# while a pose is settled the drivetrain's pose is read once in this many loops
SETTLED_READ_EVERY_LOOPS = 5


class TempoAuto:
    """
    a finalized auto routine. Build via Composer.build().

    all coordinates authored in one alliance's frame; when the robot is on
    the opposite alliance, Mirroring.flip() transforms them before the
    core sequencer sees them.
    """

    @dataclass(frozen=True)
    class Progress:
        """which leg, of how many, and for how long, in one record."""
        leg: int
        of: int
        elapsed_s: float

    class Phase(enum.Enum):
        NOT_STARTED    = "NOT_STARTED"
        PRE_BLOCKING   = "PRE_BLOCKING"
        DRIVING        = "DRIVING"
        POST_BLOCKING  = "POST_BLOCKING"
        WAITING        = "WAITING"
        DONE           = "DONE"
        CANCELLED      = "CANCELLED"
        #: the leg's arrive_with command drives the robot; Tempo commands
        #: nothing until the command ends or the leg gives up.
        HANDED_OFF     = "HANDED_OFF"

    def __init__(
        self,
        start_pose: "Optional[Pose2d]",
        origin_alliance: Alliance,
        runtime_alliance_supplier: Optional[Callable[[], Alliance]],
        reset_odometry: bool,
        segments: List["SegmentSpec"],
        avoid_zone_mask: int,
        custom_avoid_zones: List["AvoidZone"],
        tree_layout: Optional[TreeSlotLayout] = None,
        start_bias: Optional["Bias"] = None,
    ) -> None:
        # None for a route that starts wherever the robot is.
        self._start_pose = None if start_pose is None else as_pose(start_pose, "start pose")
        # the bias on the start pose, serialized as the route's startBias, or None.
        self._start_bias = start_bias
        self._origin_alliance = origin_alliance
        self._runtime_alliance_supplier = runtime_alliance_supplier
        self._reset_odometry = reset_odometry
        self._segments = segments
        self._tree_layout = tree_layout if tree_layout is not None else TreeSlotLayout.build(segments)
        self._avoid_zone_mask = avoid_zone_mask
        self._custom_avoid_zones = custom_avoid_zones
        # the slot its frozen route keeps its authored route in, shared by every
        # runtime of that route (_route_config.RouteSlot), on a route with a
        # fixed start and fixed targets; None where the route is this
        # runtime's own.
        self._route_slot = None
        # what each leg's own replanning config states, None for a leg without
        # one: resolved against the robot's config at each build.
        self._leg_replanning: tuple = ()
        # each leg's Speed level, None for a leg with limits of its own: the
        # core resolves a level under the config each build reads.
        self._speed_levels: tuple = ()
        # the config handle the legs' Speed limits were last read from
        self._levels_from = None
        # set on the runtime of a Setlist connector; see _skipped_leg_message.
        self._connector = False
        # the first leg of each group _no_route_lines has given.
        self._no_route_given: List[int] = []
        # a reactive aim decides the heading the legs after it start (and
        # hold) from, and a Rotation Lock drops the headings inside it: on
        # such a route the core has the heading an arrival checks.
        self._headings_from_core = any(
            (spec.aims and not spec.rotation.keyframes) or spec.rotation.rotation_locks
            for spec in segments)
        # the start was the robot's live pose, which _start_from named.
        self._started_from_live = False

        # runtime flip state, resolved on first use.
        self._runtime_alliance: Optional[Alliance] = None
        self._flipped: bool = False
        self._flip_center: Optional[_Point] = None
        self._flip_symmetry: int = 0
        # (segment index, runtime-frame HeadingSpec) for the segment last asked
        # about; see _current__heading_spec.
        self._heading_spec_cache: Optional[tuple] = None

        # Snapshots for queries after the core handle closes. Queries read the
        # core while the handle is open; these fields do not advance during a run.
        self._phase = TempoAuto.Phase.NOT_STARTED
        self._current_segment_index: int = -1
        self._replans_at_close: int = 0
        self._last_replan_at_close: Optional[float] = None
        self._replan_failed_at_close: bool = False
        self._skipped_at_close: List[int] = []
        self._missed_at_close: List[int] = []
        self._failed_at_close: List[int] = []
        # once closed, no core runtime is ever built again: a tick returns
        # rest and changes nothing, and the start pose answers from this
        # snapshot (the authored pose when the auto closed before it resolved).
        self._closed: bool = False
        # how many plans of the first leg the warm-up asked for from the robot's pose
        self._live_plans_asked: int = 0
        # how many poses the warm-up has passed to the core
        self._live_poses_reported: int = 0
        # the pose the core last called settled, what that call returned, and
        # the warm-ups that have passed no pose on since
        self._pose_settled: bool = False
        self._settled_x_m: float = 0.0
        self._settled_y_m: float = 0.0
        self._settled_heading_rad: float = 0.0
        self._settled_cached: bool = False
        self._settled_loops: int = 0
        # the reset policy a route command last warmed this runtime under, and
        # whether it reports the robot's pose under it
        self._pose_policy: Optional[str] = None
        self._pose_wanted: bool = False
        self._runtime_start_pose_at_close: Optional[_Pose] = None
        self._fault_reason_at_close: Optional[str] = None

        # Path pre-generation ("plan N ahead"): how many upcoming planning units
        # the core pre-builds while driving, so a unit's path is ready the instant
        # it begins. 0 (the default) builds nothing extra. Carried in the route
        # JSON, so it must be set before the first tick.
        self._preplan_ahead: int = 0

        # Auto wall-clock start (relative to now_s=0), the base for progress().
        self._auto_start_time_s: float = float("nan")
        # the auto clock's anchor in the tick time base, applied at the first
        # tick; NaN until _anchor_auto_clock, in which case the clock starts at
        # the first tick.
        self._auto_clock_anchor_s: float = float("nan")
        # what the pose getter reported just before the robot code reset
        # odometry to the runtime start as this run began, while the core
        # waits for the getter to show the reset; None otherwise.
        self._pose_before_reset: Optional[_Pose] = None

        # the core sequencer shell, built lazily at first use once the runtime
        # alliance is knowable.
        self._native_rt = None
        # a throwaway route Tempo.warmup() ticks, built as the core's warm-up
        # (config.warmup): the core says nothing about how its legs drive
        self._warmup_route = False
        # the measured motion the next tick hands the core, robot-relative;
        # None when none waits.
        self._measured_motion: Optional[tuple] = None
        # the runtime makes each plan in the tick that needs it
        # (_replay_planning).
        self._replays_planning = False
        # a robot runtime with this plan wait, whatever the environment says
        # (_robot_planning).
        self._robot_plan_wait_s: Optional[float] = None
        # Dedupe key for the synthesized blocking drain: phase * 1e6 + segment.
        self._native_blocking_drained_key = -1
        self._live_gains = None
        # the logging items a route command asked the core for.
        self._log_mask = 0
        # the config this runtime's route was built against; None when Tempo
        # was not configured.
        from .tempo_facade import Tempo
        self._built_config = Tempo.config() if Tempo.is_ready() else None
        # the authored route, the config and the planning mode the core
        # runtime was built from, and a weak reference to the game pack it was
        # built on; None until it is built.
        self._built_route = None
        self._built_config_handle = None
        self._built_planning: Optional[tuple] = None
        # a Setlist's drive to a route's start: the config and the route it
        # was made from, which every runtime of it is built from.
        self._connector_route: Optional[tuple] = None
        self._built_pack: Any = None
        # the drive a Setlist route flows into at its end: a supplier of the
        # core's flow request, read as the core runtime is built; None for a
        # route that ends at rest.
        self._flow_request: Optional[Callable[[], Any]] = None

    # public lifecycle

    def tick(self, current_pose: "Pose2d", now_s: float) -> "ChassisSpeeds":
        """Compute robot-relative chassis speeds for this tick from the robot's
        field pose (a wpimath ``Pose2d``). Returns zero speeds in non-DRIVING
        phases and after :meth:`close`, when nothing is driven and nothing
        changes.

        a pose with a non-finite coordinate is a loop without a pose: the
        command is zero, the legs hold, and the auto clock, match_time moments
        and give-up times run."""
        return out_speeds(self._tick(as_pose(current_pose, "current pose"), now_s))

    def _tick(self, current_pose: _Pose, now_s: float) -> _Speeds:
        """:meth:`tick` on the private values the command loop and simulator use."""
        if self._closed:
            return _Speeds.ZERO
        if not math.isfinite(now_s):
            self._measured_motion = None
            if self._native_rt is not None:
                self._native_rt._reject_input(current_pose, now_s)
            return _Speeds.ZERO
        # a tick without a pose goes to the core like any other: the auto
        # clock starts on the first tick either way, matchTime moments and a
        # leg's clock triggers and give-up time run on it, and the core holds
        # every leg at rest until a tick brings a pose.
        first_tick = math.isnan(self._auto_start_time_s)
        if first_tick:
            self._auto_start_time_s = (
                now_s if math.isnan(self._auto_clock_anchor_s) else self._auto_clock_anchor_s)
        if self._phase == TempoAuto.Phase.CANCELLED:
            return _Speeds.ZERO
        self._ensure_native()
        if first_tick and not math.isnan(self._auto_clock_anchor_s):
            self._native_rt.anchor_auto_clock(self._auto_clock_anchor_s)
        if first_tick and self._pose_before_reset is not None:
            self._native_rt.await_start_reset(self._pose_before_reset)
        if self._measured_motion is not None:
            self._native_rt.set_measured_motion(*self._measured_motion)
            self._measured_motion = None
        return self._native_rt.tick(current_pose, now_s)

    def _set_measured_motion(self, vx_mps: float, vy_mps: float, omega_rad_ps: float) -> None:
        """the drivetrain's measured robot-relative motion, handed to the core
        with the next tick: the route's first command, and the first after an
        arrive_with hand-off, steps from it within the leg's limits rather than
        from rest. A non-finite component reports nothing."""
        motion = (float(vx_mps), float(vy_mps), float(omega_rad_ps))
        isfinite = math.isfinite
        if isfinite(motion[0]) and isfinite(motion[1]) and isfinite(motion[2]):
            self._measured_motion = motion

    def _is_tick_fault(self, error: BaseException) -> bool:
        """True if :meth:`tick` raised ``error`` for a tick fault: the core
        refused the tick, or a custom controller, output filter or
        control-session check raised inside it. A robot-code predicate or
        supplier that raised is not one."""
        return self._native_rt is not None and self._native_rt.is_tick_fault(error)

    def _fault_reason(self) -> Optional[str]:
        """why the run faulted, latched for the run, or None while nothing
        has faulted: a tick fault's message, or a custom controller whose end()
        raised outside a tick. Java's TempoAuto.tickFault() and C++
        TempoAuto::tick_fault() report the same. Readable after the run
        ends."""
        if self._native_rt is None:
            return self._fault_reason_at_close
        return self._native_rt.fault_reason()

    def _fault_after_last_leg(self) -> bool:
        """whether the fault is a custom controller's end() raising after the
        route's last leg ended without failing, which does not fail the
        drive."""
        return self._native_rt is not None and self._native_rt.fault_after_last_leg()

    def _faulted_leg(self) -> int:
        """the leg that was driving when a fault hit and had not ended, -1 for
        none: an arrived or failed leg, or one that never drove. The first read
        holds the answer, and comes before a cancel, which ends the phase that
        tells them apart."""
        return -1 if self._native_rt is None else self._native_rt.faulted_leg()

    def _anchor_auto_clock(self, auto_start_s: float) -> None:
        """start the auto clock ``Condition.match_time`` counts from at
        ``auto_start_s``, in the time base :meth:`tick` takes, instead of at the
        first tick. A route that runs as one step of a larger auto passes the
        moment that auto started. Ignored once the route has ticked or for a
        non-finite time."""
        if math.isnan(self._auto_start_time_s) and math.isfinite(auto_start_s):
            self._auto_clock_anchor_s = float(auto_start_s)

    def _await_start_reset(self, before: _Pose) -> None:
        """the robot code has just reset odometry to the runtime start pose,
        its pose getter having reported ``before`` just before the reset, and
        the getter may show the reset some loops late. Until a tick's pose
        stands near the start or has left ``before``, the route rests and no
        leg starts; after 0.5 s it drives from the poses the getter reports
        and warns once. Ignored once the route has ticked."""
        if math.isnan(self._auto_start_time_s):
            self._pose_before_reset = before

    def is_complete(self, now_s: float) -> bool:
        if self._native_rt is not None:
            return self._native_rt.is_complete()
        return self._phase in (TempoAuto.Phase.DONE, TempoAuto.Phase.CANCELLED)

    def wedged(self) -> bool:
        """True if the segment currently driving is wedged (commanded to move but
        not progressing); False when not driving. Use it to fail a stuck segment
        instead of waiting out the time-based trajectory clock."""
        return self._native_rt is not None and self._native_rt.wedged()

    # the core-sequencer shell

    #: Native phase codes, in `tempo_auto_phase` order; codes past the table
    #: read as CANCELLED.
    _PHASE_BY_CODE = (
        Phase.NOT_STARTED, Phase.PRE_BLOCKING, Phase.DRIVING,
        Phase.POST_BLOCKING, Phase.WAITING, Phase.DONE, Phase.CANCELLED,
        Phase.HANDED_OFF)

    def _replay_planning(self) -> None:
        """have the core runtime make each plan in the tick that needs it, so a
        run repeats tick for tick however fast it is ticked: the core's replay
        planning mode (``config.planningMode``). A simulation that steps time
        faster than a robot loop uses it; a robot never does, since the wait
        stalls its loop for the plan's length. Only before the core runtime is
        built."""
        if self._native_rt is not None:
            raise RuntimeError(
                "_replay_planning(): the core runtime is already built with its"
                " planning mode")
        self._replays_planning = True

    def _robot_planning(self, plan_wait_s: float) -> None:
        """have the core runtime plan in robot mode, holding a leg for a plan a
        worker has not made within ``plan_wait_s`` (at most 1.5 ms), whatever
        ``TEMPO_PLANNING_MODE`` says: how a test drives the robot mode through
        a suite that replays. Only before the core runtime is built."""
        if self._native_rt is not None:
            raise RuntimeError(
                "_robot_planning(): the core runtime is already built with its"
                " planning mode")
        self._robot_plan_wait_s = plan_wait_s

    def _ensure_native(self) -> None:
        """build the core sequencer on first use, once the runtime alliance is
        knowable.

        the route goes to the core here rather than at construction because an
        auto may be built before the game pack is loaded. The config and the
        pack are read as they stand at the first tick, not as they stood when
        the object was allocated.
        """
        if self._native_rt is not None:
            return
        if self._start_pose is None:
            raise RuntimeError(
                "[Tempo] a route with no start pose starts where the robot is; its"
                " command reads the robot's pose as it starts (TempoAuto._start_from)")
        from ._native_auto import NativeAutoRuntime
        from .tempo_facade import Tempo
        from . import _route_config
        config, route, planning = self._prepare_build()
        self._segments = _legs_under(self._segments, self._leg_replanning,
                                     Tempo.config().replan_settings)
        # a Setlist's drive to a route's start keeps the config it was made from
        if self._connector_route is None:
            self._built_config = Tempo.config()
        if self._runtime_alliance is None:
            self._resolve_flip_state()
        pack = Tempo.pack()
        self._built_pack = weakref.ref(pack)
        if self._warmup_route:
            ptr = _route_config.new_warmup_runtime(
                pack, config, route, self._runtime_alliance_or_origin().value)
        else:
            ptr = _route_config.new_runtime(
                pack, config, route, self._runtime_alliance_or_origin().value, planning)
        # a leg authored at a Speed reads, from here on, that level under
        # the config the runtime was built from
        if self._levels_from is not config:
            self._segments = _at_levels(self._segments, self._speed_levels, config)
            self._levels_from = config
        self._built_route = route
        self._built_config_handle = config
        self._built_planning = planning
        # a route is built for every run and every warm-up, and says its
        # lines once; the routes that did are kept by content: the route
        # and the planning mode it was built with. A Setlist's drive to a
        # route's start is kept apart from every authored route.
        said = (route.text(config, pack),
                planning if self._connector_route is None else ("connector", planning))
        rt = NativeAutoRuntime.adopt(ptr, said, self._segments, self._tree_layout)
        self._native_rt = rt
        if self._flow_request is not None:
            request = self._flow_request()
            if request is not None:
                rt.flow_into(request)
        if self._live_gains is not None:
            # apply_gains called before the first tick: carry it across.
            rt.apply_gains(self._live_gains)
        if self._log_mask:
            rt.set_log_mask(self._log_mask)

    def _runtime_alliance_or_origin(self) -> Alliance:
        return (self._runtime_alliance if self._runtime_alliance is not None
                else self._origin_alliance)

    def _prepare_build(self):
        """``(config, route, planning)`` a build under the active config reads
        (``_route_config.prepare``). A Setlist's drive to a route's start is
        built from the route and the config it was made from."""
        from . import _route_config
        if self._connector_route is not None:
            from ._planning_mode import route_config
            from .tempo_facade import Tempo
            planning = _route_config.planning_of(
                route_config(self._replays_planning, self._robot_plan_wait_s))
            if not Tempo.is_ready():
                raise _route_config.unconfigured()
            config, route = self._connector_route
            return config, route, planning
        return _route_config.prepare(self)

    def _flow_target(self):
        """``(config, route)`` this runtime would be built from under the active
        config, after the refusals writing its serialized route makes; None
        where Tempo is not configured. A Setlist route ending moving into this
        one names it to the core by these (``tempo_auto_flow_into_v2``)."""
        from ._planning_mode import route_config
        from .tempo_facade import Tempo
        if not Tempo.is_ready():
            route_config(self._replays_planning, self._robot_plan_wait_s)
            return None
        config, route, _ = self._prepare_build()
        route.text(config, Tempo.pack())
        return config, route

    def _authored_route(self):
        """the route as authored, as the core holds it: its frozen route's,
        read once per drivetrain kind and look-ahead, where the route is still
        that one. A leg with its own replanning config takes the settings it
        leaves out from the active config, and the route is read again when
        those change."""
        from . import _route_config
        from ._route_serializer import authored
        from .tempo_facade import Tempo

        config = Tempo.config()
        legs = _legs_under(self._segments, self._leg_replanning, config.replan_settings)

        def read():
            return _route_config.read_route(authored(
                self._start_pose, self._origin_alliance, legs, self._speed_levels,
                self._avoid_zone_mask, self._custom_avoid_zones, self._preplan_ahead,
                self._start_bias, self._started_from_live))

        if self._route_slot is not None and not self._started_from_live:
            key = (config.is_differential(), self._preplan_ahead)
            if not self._leg_replanning:
                return self._route_slot.get(key, read)
            return self._route_slot.latest(
                key, tuple(leg.replan_settings for leg in legs), read)
        return read()

    def _serialized_route(self) -> Optional[str]:
        """the route the core runtime is built from, under the active config,
        without building it; None where Tempo is not configured."""
        from ._planning_mode import route_config
        from ._route_serializer import with_planning
        from .tempo_facade import Tempo
        if not Tempo.is_ready():
            route_config(self._replays_planning, self._robot_plan_wait_s)
            return None
        config, route, planning = self._prepare_build()
        return with_planning(route.text(config, Tempo.pack()), _planning_keys(planning))

    def _builds_as(self, warmed: "TempoAuto") -> bool:
        """whether this runtime, not built, would be built under the active
        config from what ``warmed`` was built from: the same authored route
        (one frozen route's runtimes share it), a config every route resolves
        the same under, and the same planning mode. Refuses what a build now
        would refuse, as building it would."""
        from .tempo_facade import Tempo
        if warmed._built_route is None:
            return False
        config, route, planning = self._prepare_build()
        if planning != warmed._built_planning:
            return False
        built = warmed._built_config_handle
        if route is warmed._built_route and config.same_route(built):
            return True
        # the same route text, however its inputs differ
        pack = Tempo.pack()
        return route.text(config, pack) == warmed._built_route.text(built, pack)

    def _built_route_json(self) -> Optional[str]:
        """the serialized route the core runtime was built from, with the
        planning mode it was built with; None until it is built."""
        if self._built_route is None:
            return None
        from ._route_serializer import with_planning
        from .tempo_facade import Tempo
        return with_planning(self._built_route.text(self._built_config_handle, Tempo.pack()),
                             _planning_keys(self._built_planning))

    def _was_built(self) -> bool:
        """whether the core runtime has been built."""
        return self._built_route is not None

    def _flow_in(self, vx_mps: float, vy_mps: float, omega_rad_s: float) -> bool:
        """start the first leg from the robot moving as the route before it
        left it (field frame, runtime frame), before the first tick."""
        if self._closed:
            return False
        self._ensure_native()
        return self._native_rt.flow_in(vx_mps, vy_mps, omega_rad_s)

    def _expect_entry(self, state: tuple) -> bool:
        """plan the first leg ahead from where the route before it plans to
        hand the robot over."""
        if self._closed:
            return False
        self._ensure_native()
        return self._native_rt.expect_entry(state)

    def _planned_exit(self) -> Optional[tuple]:
        """where this route's last plan hands the robot to the next drive, or
        None."""
        if self._closed or self._native_rt is None:
            return None
        return self._native_rt.planned_exit()

    def _flowed_out(self) -> Optional[tuple]:
        """what this route left the robot doing as it ended moving into the
        next drive, or None."""
        if self._closed or self._native_rt is None:
            return None
        return self._native_rt.flowed_out()

    def _set_log_mask(self, mask: int) -> None:
        """ask the core for exactly the logging items in ``mask``, a bit
        each; carried into a runtime built later."""
        self._log_mask = mask
        if self._native_rt is not None and not self._closed:
            self._native_rt.set_log_mask(mask)

    def _read_log(self, now_s: float, frame: Any, events: Any, event_cap: int,
                  text: Any, text_cap: int) -> int:
        """the core's logging frame at ``now_s`` and its queued events into
        the caller's buffers; the events written, or 0 with no runtime."""
        if self._native_rt is None or self._closed:
            return 0
        return self._native_rt.read_log(now_s, frame, events, event_cap, text, text_cap)

    def _log_zones(self):
        """the zones the current leg plans around as ``(kind code, name,
        corners)``, the corners as flat ``[x, y, ...]`` values, or None with
        no runtime."""
        if self._native_rt is None or self._closed:
            return None
        return self._native_rt.log_zones()

    def _log_zones_raw(self):
        """:meth:`_log_zones` as the core writes them, bytes the same zones
        read the same (``NativeAutoRuntime.log_zones_raw``), or None with no
        runtime."""
        if self._native_rt is None or self._closed:
            return None
        return self._native_rt.log_zones_raw()

    def warm(self) -> None:
        """prepare the first trajectory while disabled, without starting any
        clocks or evaluating guards, aim suppliers, triggers, or control hooks.

        the first enabled driving handoff adopts the cached plan and starts
        its clock. Intended for routines driven from their authored start;
        a no-op after the runtime starts or closes.
        """
        self._warm_step()

    def _warm_step(self) -> bool:
        """:meth:`warm`, saying whether the first plan is cached: False while a
        worker still negotiates the route's junctions, with no first route, or
        once the auto runs."""
        if (self._closed or self._phase is TempoAuto.Phase.CANCELLED
                or not math.isnan(self._auto_start_time_s)):
            return False
        self._ensure_native()
        try:
            return self._native_rt.warm()
        except TempoException:
            self.cancel()
            raise

    def _pose_due(self) -> bool:
        """whether this warm-up loop reads the drivetrain's pose for
        :meth:`_warm_from_step`: every loop, and once in
        SETTLED_READ_EVERY_LOOPS while the core calls the pose settled, so a
        robot that is moved is seen within that many loops."""
        if not self._pose_settled:
            return True
        self._settled_loops += 1
        return self._settled_loops % SETTLED_READ_EVERY_LOOPS == 0

    def _warm_from_step(self, x_m: float, y_m: float, heading_rad: float, clock) -> bool:
        """:meth:`_warm_step` for a disabled robot that reports the pose
        given, in the frame the tick takes, at the time ``clock()`` reads: the
        core also plans the first leg from where the robot rests, for a route
        that keeps the robot's own pose as it starts. Once the core says
        nothing is left to plan at a pose, a pose within SETTLED_WITHIN_M and
        SETTLED_WITHIN_RAD of it is not passed on, and the clock is not read,
        except once in SETTLED_EVERY_LOOPS loops (:meth:`_pose_due` counts them)
        (``tests/fixtures/api/firstPlanSource.json``, ``settled``). A pose
        that is not finite is passed on, and the core plans nothing from it.
        The disabled loop calls this, so a core fault raises nothing here: the
        runtime's start reports it."""
        # a pose that is not finite compares false, so it is always passed on
        if (self._pose_settled and self._settled_loops < SETTLED_EVERY_LOOPS
                and abs(x_m - self._settled_x_m) <= SETTLED_WITHIN_M
                and abs(y_m - self._settled_y_m) <= SETTLED_WITHIN_M
                and abs(heading_rad - self._settled_heading_rad) <= SETTLED_WITHIN_RAD):
            return self._settled_cached
        if (self._closed or self._phase is TempoAuto.Phase.CANCELLED
                or not math.isnan(self._auto_start_time_s)):
            return False
        self._ensure_native()
        try:
            code = self._native_rt.warm_from(x_m, y_m, heading_rad, clock())
        except TempoException:
            return False
        self._live_poses_reported += 1
        if code & 2:
            self._live_plans_asked += 1
        self._pose_settled = bool(code & 4)
        self._settled_x_m = x_m
        self._settled_y_m = y_m
        self._settled_heading_rad = heading_rad
        self._settled_cached = bool(code & 1)
        self._settled_loops = 0
        return self._settled_cached

    def _warm_later_step(self) -> bool:
        """ask for the look-ahead plans of the later legs whose start the
        route fixes, with no plan of the first leg, for a route that will not
        start at its authored start: False while a worker still negotiates the
        route's junctions, or once the auto runs."""
        if (self._closed or self._phase is TempoAuto.Phase.CANCELLED
                or not math.isnan(self._auto_start_time_s)):
            return False
        self._ensure_native()
        try:
            return self._native_rt.warm_later_legs()
        except TempoException:
            self.cancel()
            raise

    def _warm_progress(self):
        """the plans the warm-up asked for that have landed and the count it
        asked for, or None with no runtime built, or a closed one."""
        if self._closed or self._native_rt is None:
            return None
        return self._native_rt.warm_progress()

    def _first_plan_source(self) -> int:
        """what the route's first leg drove, as ``tempo_auto_first_plan_source_v1``
        codes it: 0 until it is decided, with no runtime built, or once
        closed (:mod:`tempo._first_plan`)."""
        if self._closed or self._native_rt is None:
            return 0
        return self._native_rt.first_plan_source()

    def _plan_key(self) -> int:
        """identifies the plan :meth:`_planned_pose_values` samples, 0 for none.
        While it stands that polyline stands."""
        return self._native_rt.plan_key() if self._native_rt is not None else 0

    def _ahead_key(self) -> int:
        """identifies the look-ahead :meth:`_planned_pose_values_ahead`
        samples, 0 for none."""
        return self._native_rt.ahead_key() if self._native_rt is not None else 0

    def warm_consistent(self) -> bool:
        """True while the alliance this auto resolved at :meth:`warm` time still
        matches the live alliance source; a warmed runtime for the wrong color
        must be discarded, not driven."""
        if self._runtime_alliance_supplier is None or self._runtime_alliance is None:
            return True
        live = self._runtime_alliance_supplier()
        resolved = live if live is not None else Alliance.NEUTRAL
        return self._runtime_alliance is resolved

    def with_extension(self, extension) -> "TempoAuto":
        if extension is None:
            raise ValueError("extension must not be None")
        out = TempoAuto(
            self._start_pose,
            self._origin_alliance,
            self._runtime_alliance_supplier,
            self._reset_odometry,
            [replace(spec, extension=extension) for spec in self._segments],
            self._avoid_zone_mask,
            list(self._custom_avoid_zones),
            self._tree_layout,
            self._start_bias,
        )
        out._preplan_ahead = self._preplan_ahead
        out._speed_levels = self._speed_levels
        return out

    def set_preplan_ahead(self, n: int) -> None:
        """set how many upcoming planning units to pre-generate while driving
        (see :meth:`Composer.preplan_ahead`). 0 disables it; negative clamps to 0.

        Carried in the route JSON, so it only has effect before the first tick."""
        self._preplan_ahead = max(0, int(n))

    def preplan_ahead(self) -> int:
        """how many planning units this auto pre-generates ahead while driving (0 = off)."""
        return self._preplan_ahead

    def cancel(self) -> None:
        if self._native_rt is not None:
            self._native_rt.cancel()
        self._phase = TempoAuto.Phase.CANCELLED

    def _notify_blocking_done(self, now_s: float) -> None:
        """
        wrapper signal that all blocking commands for the current PRE_BLOCKING or
        POST_BLOCKING phase have finished.
        """
        if self._native_rt is not None:
            self._native_rt.notify_blocking_done(now_s)

    def _notify_segment_arrived_by_tolerance(self, now_s: float) -> None:
        """wrapper signal that the robot is within tolerance of the segment target."""
        if self._native_rt is not None:
            self._native_rt.notify_arrived(now_s)

    def _notify_handoff_done(self, now_s: float) -> None:
        """wrapper signal that the current segment's arrive_with command
        ended, which counts as the segment arriving: HANDED_OFF ->
        POST_BLOCKING."""
        if self._native_rt is not None:
            self._native_rt.notify_handoff_done(now_s)

    def _notify_handoff_refused(self, now_s: float) -> None:
        """wrapper signal that the current segment's arrive_with command
        could not start: HANDED_OFF -> DRIVING, and Tempo drives the arrival
        itself."""
        if self._native_rt is not None:
            self._native_rt.notify_handoff_refused(now_s)

    def _take_arrival(self) -> Any:
        """the arrive_with command the core handed the current leg to since
        the last call, or None."""
        if self._native_rt is None:
            return None
        return self._native_rt.take_fired_arrival()

    def _notify_segment_failed(self, now_s: float) -> None:
        """wrapper signal that the segment hit its fail-case timeout."""
        if self._native_rt is not None:
            self._native_rt.notify_failed(now_s)

    def _drain_pending_blocking_commands(self) -> List[Any]:
        """returns and clears the blocking commands for the current phase."""
        if self._native_rt is None:
            return []
        # the core holds no command objects; synthesize the drain from the
        # phase it reports, once per (phase, segment) entry.
        code = self._native_rt.phase_code()
        if code not in (1, 3):
            return []
        key = code * 1_000_000 + self._native_rt.current_segment()
        if key == self._native_blocking_drained_key:
            return []
        self._native_blocking_drained_key = key
        spec = self._native_rt.current_spec()
        # a leg that failed never stands here: the core moves past its run_after.
        return list(spec.run_before if code == 1 else spec.run_after)

    def _is_failure_fallback(self, command: Any) -> bool:
        """True when ``command`` is one of this auto's authored on_failure
        fallbacks. The wrapper uses this for ownership: other hooks end with
        the route, while a failure fallback is a recovery action that outlives
        it and runs on in the auto."""
        return any(spec.fail_case_fallback is command for spec in self._segments)

    def _drain_hook_events(self) -> List[Any]:
        """returns and clears the hook events fired since the last drain, in
        firing order, as ``(command, window_end)`` pairs: a start when
        ``window_end`` is false, the end of a ``run`` window when it is true."""
        return self._native_rt.drain_fired() if self._native_rt is not None else []

    def _drain_pending_schedule_commands(self) -> List[Any]:
        """returns and clears the hooks fired since the last drain to start
        (leg-entry hooks, ``run`` triggers, and fallbacks for skipped legs)."""
        if self._native_rt is None:
            return []
        return [command for command, ended in self._native_rt.drain_fired() if not ended]

    # queries

    @property
    def phase(self) -> "TempoAuto.Phase":
        if self._native_rt is not None:
            code = self._native_rt.phase_code()
            if 0 <= code < len(self._PHASE_BY_CODE):
                return self._PHASE_BY_CODE[code]
            return TempoAuto.Phase.CANCELLED
        return self._phase

    @property
    def _current_segment(self) -> int:
        if self._native_rt is not None:
            return self._native_rt.current_segment()
        return self._current_segment_index

    def _log_reader(self, frame: Any, events: Any, event_cap: int, text: Any,
                    text_cap: int) -> Any:
        """:meth:`_read_log` into these buffers as one call taking the time
        alone (``NativeAutoRuntime.log_reader``), or None with no runtime."""
        if self._native_rt is None or self._closed:
            return None
        return self._native_rt.log_reader(frame, events, event_cap, text, text_cap)

    def _phase_segment_key(self) -> tuple:
        """:attr:`phase`, :attr:`_current_segment` and :meth:`_plan_key` from
        one read of the core's status."""
        if self._native_rt is not None:
            code, segment, key = self._native_rt.phase_segment_key()
            if 0 <= code < len(self._PHASE_BY_CODE):
                return self._PHASE_BY_CODE[code], segment, key
            return TempoAuto.Phase.CANCELLED, segment, key
        return self._phase, self._current_segment_index, 0

    def _phase_and_segment(self) -> tuple:
        """:attr:`phase` and :attr:`_current_segment` from one read of the
        core's status."""
        if self._native_rt is not None:
            code, segment = self._native_rt.phase_and_segment()
            if 0 <= code < len(self._PHASE_BY_CODE):
                return self._PHASE_BY_CODE[code], segment
            return TempoAuto.Phase.CANCELLED, segment
        return self._phase, self._current_segment_index

    @property
    def _segment_count(self) -> int:
        return len(self._segments)

    @property
    def reset_odometry(self) -> bool:
        return self._reset_odometry

    @property
    def start_pose(self) -> "Pose2d":
        """the authored start pose, in the authoring alliance's frame."""
        return out_pose(self._start_pose)

    @property
    def alliance(self) -> Alliance:
        return self._origin_alliance

    @property
    def runtime_alliance(self) -> Optional[Alliance]:
        return self._runtime_alliance

    @property
    def is_flipped(self) -> bool:
        return self._flipped

    def _current_segment_spec(self) -> Optional["SegmentSpec"]:
        return self._segment_spec(self._current_segment)

    def _segment_spec(self, index: int) -> Optional["SegmentSpec"]:
        """leg ``index``'s spec, or None for an index outside the route."""
        if index < 0 or index >= len(self._segments):
            return None
        return self._segments[index]

    def _current_segment_target(self) -> Optional[_Point]:
        """the active segment's target in the runtime frame (mirrored when flipped).

        the WPILib adapter compares this against the robot's (runtime-frame) pose for
        tolerance arrival; the raw authored target would never converge on the red alliance.
        """
        if self._native_rt is not None:
            return self._native_rt.current_target()
        spec = self._current_segment_spec()
        if spec is None:
            return None
        return Mirroring.flip_point(spec.target, self._flip_center, self._flip_symmetry) if self._flipped else spec.target

    def _current__heading_spec(self):
        """the active segment's rotation profile in the runtime frame (mirrored
        when flipped).

        the mirrored profile is built once per segment and reused: the arrival
        predicate asks for it every DRIVING tick, and a HeadingSpec never
        changes after the route freezes, so rebuilding it per tick is pure cost.
        """
        index = self._current_segment
        if index < 0 or index >= len(self._segments):
            return None
        cached = self._heading_spec_cache
        if cached is not None and cached[0] == index:
            return cached[1]
        rotation = self._segments[index].rotation
        if self._flipped:
            rotation = Mirroring.flip__heading_spec(
                rotation, self._flip_center, self._flip_symmetry)
        self._heading_spec_cache = (index, rotation)
        return rotation

    def _current_target_heading_rad(self) -> Optional[float]:
        """the heading the active segment aims to end at, or ``None`` when there is
        none to be 'within'.

        a heading-coupled law (RAMSETE) puts the chassis on the path tangent
        and never reads the rotation profile, so gating arrival on that profile parks
        the robot a centimetre from its target forever. Same reasoning as
        ``facing_travel()``: there is nothing determinate to be within.

        a reactive aim with no baked keyframe (``.aim_target(point)``, a pose
        or a supplier) is the same case: the core steers toward the aim while the
        profile only holds the start heading, so a gate on that heading never
        passes. Composer treats such a leg as having no determinate end heading.
        """
        segment = self._current_segment_spec()
        if (segment is not None and segment.follow_mode is not None
                and segment.follow_mode._is_heading_coupled):
            return None
        if segment is not None and segment.aims and not segment.rotation.keyframes:
            return None
        if self._headings_from_core and self._native_rt is not None:
            # the core knows the heading the legs after a reactive aim start
            # from.
            return self._native_rt.current_target_heading()
        rotation = self._current__heading_spec()
        return None if rotation is None else rotation.target_heading_rad()

    def _arrived_by_tolerance(
        self,
        robot_pose: _Pose,
        translation_tolerance_m: float,
        rotation_tolerance_rad: float,
    ) -> bool:
        """the arrival test for the active leg: inside the translation tolerance of
        its target, and (only when the leg has a determinate end heading) inside
        the rotation tolerance of it.

        the WPILib adapter and the headless ``SimRun`` harness both drive legs to
        completion through this one method, so a route that arrives in simulation
        arrives on the robot by the same test.
        """
        if robot_pose is None:
            return False
        if self._native_rt is not None:
            distance = self._native_rt.current_target_distance(robot_pose)
        else:
            target = self._current_segment_target()
            if target is None:
                return False
            distance = hypot(robot_pose.x_m - target.x_m, robot_pose.y_m - target.y_m)
        # written to fail on NaN: every comparison with NaN is False, and one
        # NaN odometry frame must not end a leg.
        if not (distance <= translation_tolerance_m):
            return False
        target_heading = self._current_target_heading_rad()
        if target_heading is None:
            return True
        delta = robot_pose.heading_rad - target_heading
        return abs(math.atan2(math.sin(delta), math.cos(delta))) <= rotation_tolerance_rad

    def _runtime_start_pose(self) -> _Pose:
        """the start pose in the runtime (actual-alliance) frame, mirrored when flipped.

        resolves flip state on first call so the adapter can seed odometry to where the
        robot physically is, not the authored (blue) start.
        """
        if (not self._closed and self._native_rt is None and self._start_pose is not None
                and self._reads_targets_at_start()):
            # the route is built once its targets are read; its start is known before that
            if self._runtime_alliance is None:
                self._resolve_flip_state()
            return self._runtime_frame_start_pose()
        return self._runtime_start_pose_built()

    def _runtime_start_pose_built(self) -> _Pose:
        """:meth:`_runtime_start_pose` read from the core runtime, building it."""
        if self._closed:
            return self._runtime_start_pose_at_close
        self._ensure_native()
        # _ensure_native resolves the flip fields used by the
        # runtime_alliance and is_flipped queries.
        from_core = self._native_rt.runtime_start_pose()
        return from_core if from_core is not None else self._runtime_frame_start_pose()

    def _runtime_frame_start_pose(self) -> _Pose:
        """the authored start in the runtime frame: the same pose the core reports."""
        return _AllianceFrame(self._runtime_alliance, self._flipped,
                              self._flip_center, self._flip_symmetry).pose(self._start_pose)

    def _segments_view(self) -> List["SegmentSpec"]:
        """Read-only snapshot of this auto's segments."""
        return list(self._segments)

    def _current_segment_elapsed_s(self, now_s: float) -> float:
        if self._native_rt is None:
            return float("nan")
        return self._native_rt.segment_elapsed_s(now_s)

    def _auto_elapsed_s(self, now_s: float) -> float:
        if math.isnan(self._auto_start_time_s):
            return float("nan")
        return now_s - self._auto_start_time_s

    def _planned_poses(self, count: int) -> list:
        if self._native_rt is None:
            return []
        return self._native_rt.planned_poses(count)

    def _planned_poses_ahead(self, count_per_unit: int) -> list:
        """Polyline of every pre-generated upcoming planning unit, concatenated in drive order,
        the look-ahead the planner has already computed past the current segment (and past any
        STOP/wait boundaries) via :meth:`preplan_ahead`. Empty when pre-generation is off or nothing
        is cached yet. Purely for visualization; does not affect driving."""
        if self._native_rt is None:
            return []
        return self._native_rt.planned_poses_ahead(count_per_unit)

    def _planned_pose_values(self, count: int) -> list:
        """:meth:`_planned_poses` as flat ``[x, y, heading, ...]`` values, for
        the WPILib adapter, which builds its own poses from them."""
        if self._native_rt is None:
            return []
        return self._native_rt.planned_pose_values(count)

    def _planned_pose_bytes(self, count: int) -> bytes:
        """:meth:`_planned_pose_values` as native doubles in bytes, which the
        same plan reads the same."""
        if self._native_rt is None:
            return b""
        return self._native_rt.planned_pose_bytes(count)

    def _planned_pose_values_ahead(self, count_per_unit: int) -> list:
        """:meth:`_planned_poses_ahead` as flat values, as :meth:`_planned_pose_values`."""
        if self._native_rt is None:
            return []
        return self._native_rt.planned_pose_values_ahead(count_per_unit)

    def apply_gains(self, gains) -> None:
        """replace the follower PID gains live: the running leg immediately,
        every later leg as it starts, and across replans. Route commands call
        it when a live config's gain callables answer new values."""
        if gains is None:
            raise ValueError("gains must not be None")
        self._live_gains = gains
        if self._native_rt is not None:
            self._native_rt.apply_gains(gains)

    def replans(self) -> int:
        """how many replans have installed a new trajectory so far, across all legs."""
        if self._native_rt is not None:
            return self._native_rt.replan_stats()[0]
        return self._replans_at_close

    def last_replan_at(self):
        """when the last replan installed (the tick clock), or ``None`` if none has."""
        if self._native_rt is None:
            return self._last_replan_at_close
        at = self._native_rt.replan_stats()[1]
        return None if math.isnan(at) else at

    def replan_failed(self) -> bool:
        """True once any replan attempt failed outright (no route / pose in an
        obstacle). The auto keeps driving the old trajectory rather than
        stopping. Latched for the routine."""
        if self._native_rt is not None:
            return self._native_rt.replan_stats()[2]
        return self._replan_failed_at_close

    def skipped_segments(self) -> int:
        """how many legs were dropped because the planner found no route to
        their target. Zero on a healthy run.

        Dropping the leg keeps a doomed one from hanging the auto. A route that
        skipped every leg finishes exactly like one that drove them all, so this
        count is what tells the two apart, alongside :meth:`replan_failed`."""
        if self._native_rt is not None:
            return self._native_rt.skipped_count()
        return len(self._skipped_at_close)

    def skipped_segment_indices(self) -> List[int]:
        """which legs were dropped for want of a route, in drive order (0-based,
        matching the order of the ``.to(...)`` calls that authored them)."""
        if self._native_rt is not None:
            return self._native_rt.skipped_segments()
        return list(self._skipped_at_close)

    def missed_segments(self) -> int:
        """how many legs drove but ended out of tolerance. Zero on a healthy run.

        the other half of "the auto finished but nothing happened":
        :meth:`skipped_segments` counts legs that never ran, this counts legs
        that ran and missed. A leg is held until everything attached to it is
        done, so a leg lands here only once it has run out of ways to arrive:
        its ``give_up_after`` deadline expired, the fail-case watchdog gave up
        on a wedged robot, or it stopped closing on its target and the settle
        bound ended it. A leg ended by its ``until`` condition was authored to
        stop on a sensor, so its target was not a promise and it is not counted."""
        if self._native_rt is not None:
            return self._native_rt.missed_count()
        return len(self._missed_at_close)

    def _failed_segment_indices(self) -> List[int]:
        """the legs that failed, in drive order: gave up on their time,
        stalled, owed a required crossing or had no route. A leg that ended
        outside its tolerance is missed but has not failed."""
        if self._native_rt is not None:
            return self._native_rt.failed_segments()
        return list(self._failed_at_close)

    def missed_segment_indices(self) -> List[int]:
        """which legs ended out of tolerance, in drive order (0-based). For a
        merged flow-through group this is the group's final leg; the interior
        vias are passed in flight and have no arrival of their own."""
        if self._native_rt is not None:
            return self._native_rt.missed_segments()
        return list(self._missed_at_close)

    def _skipped_leg_message(self, index: int) -> str:
        """the console line for a leg with no plannable route. A connector's one
        leg is the drive to the next route's start and carries no hooks, so it is
        not called a leg."""
        target = self._segment_target(index)
        where = "" if target is None else f" (target {target.x_m}, {target.y_m})"
        if self._connector:
            return (f"[Tempo] the drive to the next route's start{where}"
                    " has no plannable route; skipped")
        return (f"[Tempo] leg {index + 1}{where} has no plannable route;"
                " skipped, including its hooks")

    def _no_route_lines(self, auto_name: str) -> List[str]:
        """the console lines for the planning groups whose warm-up plan found
        no route (``tempo_auto_warm_no_route_v1``), in the words of
        ``tests/fixtures/api/noRouteWarning.json``, with ``auto_name`` as the
        auto. Each group is given once for this runtime. Empty with no runtime
        built, for a connecting drive, or once the auto runs."""
        if (self._closed or self._native_rt is None or self._connector
                or not math.isnan(self._auto_start_time_s)):
            return []
        lines = []
        for first, last in self._native_rt.warm_no_route(len(self._segments)):
            if first > last or last >= len(self._segments) or first in self._no_route_given:
                continue
            self._no_route_given.append(first)
            if self._start_pose is None or self._started_from_live:
                route = "the route from the robot's pose"
            else:
                start = self._start_pose
                route = f"the route from ({start.x_m:.2f}, {start.y_m:.2f})"
            a = self._segments[first].target
            b = self._segments[last].target
            if first == last:
                where = f"to waypoint {first + 1} ({a.x_m:.2f}, {a.y_m:.2f})"
                check = "that waypoint"
            else:
                where = (f"through waypoints {first + 1} to {last + 1} "
                         f"(({a.x_m:.2f}, {a.y_m:.2f}) to ({b.x_m:.2f}, {b.y_m:.2f}))")
                check = "those waypoints"
            lines.append(
                f"[Tempo] auto '{auto_name}': no path was found {where} of {route}; when"
                " the auto runs, the robot skips every leg it finds no path for, with its"
                f" commands. Check {check} against the field's obstacles and the route's"
                " avoid regions.")
        return lines

    def _segment_target(self, index: int) -> Optional[_Point]:
        """Leg ``index``'s target in the runtime frame (mirrored when flipped),
        or ``None`` for an index the route does not have."""
        if index < 0 or index >= len(self._segments):
            return None
        target = self._segments[index].target
        if self._flipped:
            return Mirroring.flip_point(target, self._flip_center, self._flip_symmetry)
        return target

    #: how many samples planned_path() returns.
    _PLANNED_PATH_SAMPLES = 250

    def planned_path(self) -> list:
        """the remaining planned path as wpimath ``Pose2d`` values, sampled
        densely enough to draw."""
        return out_pose_values(self._planned_pose_values(self._PLANNED_PATH_SAMPLES))

    def progress(self, now_s: float) -> "TempoAuto.Progress":
        """where the routine is: which leg, of how many, and for how long."""
        if self._native_rt is not None:
            from_core = self._native_rt.progress_raw(now_s)
            if from_core is not None:
                return TempoAuto.Progress(*from_core)
        return TempoAuto.Progress(
            self._current_segment_index, self._segment_count,
            self._auto_elapsed_s(now_s))

    def expected_pose(self, now_s: float) -> "Optional[Pose2d]":
        """The time-indexed reference pose the follower is tracking, as a
        wpimath ``Pose2d``, or ``None`` when not driving."""
        return out_pose(self._expected_pose(now_s))

    def _expected_pose(self, now_s: float) -> Optional[_Pose]:
        if self._native_rt is None:
            return None
        return self._native_rt.expected_pose(now_s)

    def close(self) -> None:
        if self._native_rt is not None:
            # questions asked AFTER the auto have to outlive the runtime that
            # knows the answers, so snapshot them before the handle goes away.
            completed, last_s, failed = self._native_rt.replan_stats()
            self._replans_at_close = completed
            self._last_replan_at_close = None if math.isnan(last_s) else last_s
            self._replan_failed_at_close = failed
            self._skipped_at_close = self._native_rt.skipped_segments()
            self._missed_at_close = self._native_rt.missed_segments()
            self._failed_at_close = self._native_rt.failed_segments()
            self._phase = self.phase
            self._current_segment_index = self._native_rt.current_segment()
            start = self._native_rt.runtime_start_pose()
            self._runtime_start_pose_at_close = (
                start if start is not None else self._runtime_frame_start_pose())
            native_rt = self._native_rt
            faulted = native_rt.fault_reason() is not None
            try:
                native_rt.close()
            finally:
                # closing ends a driving leg's controller, and an end() that
                # raises there latches its reason and cancels the run, so the
                # reason is read after the close and the phase reads CANCELLED.
                # A run that had already faulted keeps its phase and first
                # reason, as Java's TempoAuto.close adopts them.
                self._fault_reason_at_close = native_rt.fault_reason()
                if not faulted and self._fault_reason_at_close is not None:
                    self._phase = TempoAuto.Phase.CANCELLED
                self._native_rt = None
                self._closed = True
        if self._runtime_start_pose_at_close is None:
            self._runtime_start_pose_at_close = self._start_pose
        self._closed = True

    def __enter__(self) -> "TempoAuto":
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def _starts_at_live_pose(self) -> bool:
        """whether this route starts wherever the robot is, from a pose
        :meth:`_start_from` names."""
        return self._start_pose is None or self._started_from_live

    def _awaits_live_start(self) -> bool:
        """whether this route still waits for :meth:`_start_from` to name its start."""
        return self._start_pose is None

    def _start_from(self, live: _Pose) -> None:
        """start a route with no start pose from ``live``, the robot's pose in the
        field frame it drives in. The pose goes into the route's authored frame,
        mirrored when the route runs flipped, as a connecting drive's start does,
        so the first plan begins at the robot; every leg holding the heading the
        route starts with holds the robot's. Only before the core runtime is
        built."""
        if live is None:
            raise ValueError("live must not be None")
        if self._native_rt is not None:
            raise RuntimeError(
                "_start_from(): the core runtime is already built with its start")
        if self._runtime_alliance is None:
            self._resolve_flip_state()
        authored = (Mirroring.flip_pose(live, self._flip_center, self._flip_symmetry)
                    if self._flipped else live)
        self._start_pose = authored
        self._started_from_live = True
        self._segments = _starting_at(self._segments, authored.heading_rad)

    def _reads_targets_at_start(self) -> bool:
        """whether a leg's target is still to be read from its supplier."""
        return any(spec.target_supplier is not None for spec in self._segments)

    def _read_targets(self) -> None:
        """read each leg's target supplier once, on the robot loop as the run
        starts, and drive to what it answers as to a fixed target. The value is
        in the field frame, so on a route that runs flipped it goes into the
        authored frame mirrored, and the core mirrors it back: the robot drives
        to the value as given. A pose names the leg's arrival heading; a point
        names none. Only before the core runtime is built. Returns ``None``, or
        ``(leg, line, recovery)`` for the first supplier that answered no target
        or raised: the leg counting from 0, the console line, and the leg's
        run_on_failure recovery or ``None``, with the targets left unread."""
        from ._heading_spec import HeadingSpec, Keyframe

        if self._native_rt is not None:
            raise RuntimeError(
                "_read_targets(): the core runtime is already built with its targets")
        if self._runtime_alliance is None:
            self._resolve_flip_state()
        out = []
        for spec in self._segments:
            if spec.target_supplier is None:
                out.append(spec)
                continue
            value, failure = spec.target_supplier.read(len(out) + 1)
            if failure is not None:
                return len(out), failure, spec.fail_case_fallback
            x, y, heading = value
            target = _Point(x, y)
            if self._flipped:
                target = Mirroring.flip_point(target, self._flip_center, self._flip_symmetry)
            rotation = spec.rotation
            if not math.isnan(heading):
                if self._flipped:
                    heading = Mirroring.flip_heading(heading, self._flip_symmetry)
                rotation = HeadingSpec(
                    rotation.start_heading_rad, rotation.face_travel,
                    list(rotation.keyframes) + [Keyframe(1.0, heading, None)],
                    rotation.rotation_locks, False)
            out.append(replace(spec, target=target, rotation=rotation, target_supplier=None))
        self._segments = out
        return None

    # internal

    def _preset_runtime_alliance(self, alliance: Optional[Alliance]) -> None:
        """resolve the runtime alliance as ``alliance``, an answer of the
        alliance source read on the robot loop, instead of asking the source
        here: a runtime is built on a helper thread, and a team's source may
        read state only the loop writes. A route with no source keeps its
        authored frame. Only before the core runtime is built."""
        if self._native_rt is not None:
            raise RuntimeError(
                "_preset_runtime_alliance(): the core runtime is already built")
        if self._runtime_alliance_supplier is None:
            return
        self._apply_runtime_alliance(alliance)

    def _resolve_flip_state(self) -> None:
        if self._runtime_alliance_supplier is None:
            self._runtime_alliance = self._origin_alliance
            self._flipped = False
            self._flip_center = None
            self._flip_symmetry = 0
            return
        self._apply_runtime_alliance(self._runtime_alliance_supplier())

    def _apply_runtime_alliance(self, runtime: Optional[Alliance]) -> None:
        (self._runtime_alliance, self._flipped, self._flip_center,
         self._flip_symmetry) = _resolve_alliance_frame(self._origin_alliance, runtime)

    @staticmethod
    def _pack():
        from . import tempo_facade
        return tempo_facade.Tempo.pack()


def _starting_at(legs: List["SegmentSpec"], heading_rad: float) -> List["SegmentSpec"]:
    """``legs`` with each leg chained from a route's start holding ``heading_rad``:
    the leading legs a route with no start pose leaves NaN until a run names the
    robot's heading."""
    from ._heading_spec import HeadingSpec

    out = []
    for leg in legs:
        rotation = leg.rotation
        if math.isnan(rotation.start_heading_rad):
            leg = replace(leg, rotation=HeadingSpec(
                heading_rad, rotation.face_travel, rotation.keyframes,
                rotation.rotation_locks, rotation.free_heading))
        out.append(leg)
    return out
