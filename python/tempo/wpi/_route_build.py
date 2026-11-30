"""Builds or warms a route command's runtime off the robot loop, matching
Java's ``RouteBuild``.

Before starting the work, the loop reads the alliance source and captures the
reset policy, config and game pack (``_build_inputs``). The build uses those
inputs to resolve the runtime's frame and configuration. In robot planning
mode, the loop does not wait for the build. :meth:`RouteBuild.landed` reports
completion and :meth:`RouteBuild.take` collects the result.

:meth:`RouteBuild.hurry` moves a queued build to the urgent helper and stops
requesting a first plan. If the background helper has already started, the
urgent helper starts a second build because a thread at nice 19 may be starved
by a busy thread at nice 0. The first result is used and the other runtime is
closed. :meth:`RouteBuild.discard` cancels queued work. Work already running
closes its result on the thread that built it.
"""

from __future__ import annotations

import threading
import time
import weakref
from typing import Any, Callable, NamedTuple, Optional

from .. import _background, _build_inputs


class Warmed(NamedTuple):
    """what a build hands back: the runtime, whether the plans its warm-up asks
    for have been asked for (the first plan standing, for a route from its
    authored start), or the failure."""
    auto: Any
    planned: bool
    failure: Optional[BaseException]


def resets(policy: str, auto: Any) -> bool:
    """whether ``auto`` drives from its authored start under ``policy``; a
    route with no start pose never does."""
    if auto._starts_at_live_pose():
        return False
    return policy == "force_reset" or (policy == "authored" and auto.reset_odometry)


def plans_first_leg_ahead(policy: str, auto: Any) -> bool:
    """whether the core plans ``auto``'s first leg from its authored start
    under ``policy``, so the warm-up plans it ahead: a route with a start pose,
    whether or not it resets odometry and whether or not a run reaches it
    after another. A route that starts at the robot's pose plans its first leg
    from the live pose."""
    return not auto._starts_at_live_pose()


def warms_from_live_pose(policy: str, auto: Any) -> bool:
    """whether the warm-up also plans ``auto``'s first leg from where the
    disabled robot rests: a route with a start pose that may start its run
    (``"authored"``) and does not reset odometry to that start, so it begins
    wherever the robot's pose says it is."""
    return (policy == "authored" and plans_first_leg_ahead(policy, auto)
            and not resets(policy, auto))


def _close(warmed: Warmed) -> None:
    if warmed is not None and warmed.auto is not None:
        warmed.auto.close()


# the builds handed to the background helper that have yet to make their
# runtime: queued, or making it now. Held weakly, so a build whose task is
# dropped unrun stops counting. Guarded by _counted_lock.
_counted_lock = threading.Lock()
_constructing: "weakref.WeakSet[_Job]" = weakref.WeakSet()


def constructing() -> bool:
    """whether a build handed to the background helper ahead of a run has
    yet to make its runtime. A loop hands over one such build at a time: the
    Python a build runs holds the GIL for milliseconds on a roboRIO, and two
    back to back overlap the loop that follows."""
    with _counted_lock:
        # a build held for room between loops runs no Python until it starts,
        # and one a loop hands over meanwhile runs ahead of it
        return any(not job.held() for job in _constructing)


def _count(job: "_Job") -> "_Job":
    with _counted_lock:
        _constructing.add(job)
    return job


def _made(job: "_Job") -> None:
    """``job`` made its runtime, failed to, or will never run."""
    with _counted_lock:
        _constructing.discard(job)


def _drop(job: "_Job", task: _background.Task) -> None:
    """stop ``job`` and drop its task: queued, it never runs and lets its
    inputs go here; running, it closes what it built on its own thread."""
    job.abandon()
    if task.discard(_close):
        _made(job)
        job.inputs.release()


class _Job:
    """the work itself, with everything it reads handed in by the loop."""

    def __init__(self, factory: Callable[[], Any], alliance: Any, policy: str,
                 existing: Any, plan: bool, inputs: _build_inputs.BuildInputs,
                 live_start: Any = None) -> None:
        # the robot's pose the loop read, where the route starts with no start
        # pose of its own.
        self.live_start = live_start
        self.factory = factory
        self.alliance = alliance
        self.policy = policy
        self.existing = existing
        # the loop may turn this on while the job is queued or building
        # (RouteBuild.ask_for_plans); the job reads it once, as it reaches the
        # plans, and keeps what it read in asked.
        self.plan = plan
        self.asked: Optional[bool] = None
        # the config and game pack the loop captured as it started the work.
        self.inputs = inputs
        # set by the loop, never signalled: a helper between two asks sees it
        # as its 20 ms pause ends, since waking a waiting helper takes a lock a
        # starved helper at nice 19 can hold for milliseconds.
        self._abandoned = False
        self._claim = threading.Lock()
        self._existing_claimed = False
        # the thread that ran the work, once one has: a test reads it.
        self.ran_on: Optional[threading.Thread] = None
        # handed over to start only in room between robot loops
        # (RouteBuild.unplanned)
        self.between_loops = False

    def claim_existing(self) -> bool:
        with self._claim:
            if self._existing_claimed:
                return False
            self._existing_claimed = True
            return True

    def abandon(self) -> None:
        self._abandoned = True

    def deferrable(self) -> bool:
        """whether nothing waits for this job yet: no loop asked for its
        plans or hurried it."""
        return not (self.plan or self._abandoned)

    def held(self) -> bool:
        """whether the job waits for room between loops: handed over that
        way, not started, and nothing waits for it."""
        return self.between_loops and self.ran_on is None and self.deferrable()

    def __call__(self) -> Warmed:
        try:
            return self.inputs.run(self._build)
        finally:
            _made(self)

    def _build(self) -> Warmed:
        self.ran_on = threading.current_thread()
        candidate = None
        try:
            if self.existing is not None:
                if not self.claim_existing():
                    return Warmed(None, False, None)
                candidate = self.existing
                # a runtime the loop made for a start is built here; a warmed
                # one already is
                candidate._runtime_start_pose()
            else:
                try:
                    candidate = self.factory()
                    candidate._preset_runtime_alliance(self.alliance)
                    if self.live_start is not None and candidate._awaits_live_start():
                        candidate._start_from(self.live_start)
                    # always build the runtime itself: native construction is
                    # also what bakes this route's planning keys into the
                    # shared per-pack cache.
                    candidate._runtime_start_pose()
                finally:
                    _made(self)
            # a route whose first leg the core plans from its authored start
            # takes its first plan and its later legs'; the core drives that
            # plan for a robot within the arrival tolerance of the start, reset
            # or not, first of its run or not. One whose first leg plans from
            # the live pose takes the later legs' alone.
            self.asked = self.plan
            planned = self.asked and (self._ask_for_plan(candidate)
                                     if plans_first_leg_ahead(self.policy, candidate)
                                     else self._ask_for_later_legs(candidate))
            return Warmed(candidate, planned, None)
        except Exception as failure:  # noqa: BLE001 - reported by the loop
            return Warmed(candidate, False, failure)

    def _ask_for_plan(self, target: Any) -> bool:
        """ask the core for the first plan, again for up to a second while a
        worker negotiates the route's junctions and plans; the loop's next
        warm-up asks once more. Returns whether the plan has landed."""
        for _ in range(50):
            if self._abandoned:
                return False
            # a worker may still hold the plan the core asked it for: asking
            # again takes it in once it has landed, and a plan stands to be
            # sampled from then on.
            target._warm_step()
            if target._plan_key() != 0:
                return True
            time.sleep(0.02)
        return False

    def _ask_for_later_legs(self, target: Any) -> bool:
        """ask the core for the later legs' plans, again for up to a second
        while a worker negotiates the route's junctions; the loop's next
        warm-up asks once more. Returns whether they were asked for."""
        for _ in range(50):
            if self._abandoned:
                return False
            if target._warm_later_step():
                return True
            time.sleep(0.02)
        return False


class RouteBuild:
    """one build in flight, and the urgent rebuild a hurry may add."""

    def __init__(self, job: _Job, task: _background.Task) -> None:
        self._job = job
        self._task = task
        self._rescue_job: Optional[_Job] = None
        self._rescue: Optional[_background.Task] = None

    @staticmethod
    def ahead(factory: Callable[[], Any], alliance: Any, policy: str,
              live_start: Any = None) -> "RouteBuild":
        """build a runtime ahead of a run on the background helper, with its
        first plan where the route drives from its authored start and the
        plans of the later legs whose start it fixes. A route with no start
        pose starts from ``live_start``, the robot's pose the loop read."""
        job = _count(_Job(factory, alliance, policy, None, True, _build_inputs.capture(),
                          live_start))
        return RouteBuild(job, _background.submit(job))

    @staticmethod
    def plan(runtime: Any, factory: Callable[[], Any], alliance: Any,
             policy: str) -> "RouteBuild":
        """Request plans for an existing ``runtime`` on the background helper.
        This includes the first leg if it drives from the authored start, and
        the later legs."""
        job = _Job(factory, alliance, policy, runtime, True, _build_inputs.capture())
        return RouteBuild(job, _background.submit(job))

    @staticmethod
    def unplanned(factory: Callable[[], Any], alliance: Any, policy: str,
                  between_loops: bool = False) -> "RouteBuild":
        """build a runtime ahead of a run on the background helper, with no
        plans: a registered auto's route, built as Tempo is configured so a
        start nobody warmed has one to adopt. ``between_loops`` holds the
        build until a robot loop has ended with room for it before the next,
        for as long as nothing waits for it: no loop has asked for its plans
        or hurried it."""
        job = _count(_Job(factory, alliance, policy, None, False, _build_inputs.capture()))
        if between_loops:
            job.between_loops = True
            return RouteBuild(job, _background.submit_between_loops(job, job.deferrable))
        return RouteBuild(job, _background.submit(job))

    @staticmethod
    def urgent(factory: Callable[[], Any], alliance: Any, policy: str,
               live_start: Any = None) -> "RouteBuild":
        """build a runtime a loop is about to start on the urgent helper,
        without a first plan. A route with no start pose starts from
        ``live_start``."""
        job = _Job(factory, alliance, policy, None, False, _build_inputs.capture(),
                   live_start)
        return RouteBuild(job, _background.submit_urgent(job))

    @staticmethod
    def urgent_existing(runtime: Any, factory: Callable[[], Any], alliance: Any,
                        policy: str) -> "RouteBuild":
        """build ``runtime``, which the loop made and started from the robot's
        pose and whose supplied targets it read, on the urgent helper, without
        a first plan: the start of a route that reads them on the loop."""
        job = _Job(factory, alliance, policy, runtime, False, _build_inputs.capture())
        return RouteBuild(job, _background.submit_urgent(job))

    def asks_for_plans(self) -> bool:
        """whether the build asks for the runtime's plans as well: what the
        job read as it reached them, once it has."""
        asked = self._job.asked
        return self._job.plan if asked is None else asked

    def ask_for_plans(self) -> None:
        """have a build started with no plans ask for them as well, so they
        land with the runtime. A job already past the point where it asks
        lands without them, and the next warm-up asks. Ignored once the loop
        has hurried the build to start."""
        if not self._job._abandoned:
            self._job.plan = True

    def landed(self) -> bool:
        """whether a runtime, or a failure, has landed."""
        return self._task.done() or (self._rescue is not None and self._rescue.done())

    def failed(self) -> bool:
        """whether what landed first is a failure. Only once :meth:`landed`."""
        finished = self._task if self._task.done() else self._rescue
        return self._outcome(finished).failure is not None

    def take(self) -> Warmed:
        """what landed first; the other build, if any, is discarded and closes
        what it built. Only once :meth:`landed`."""
        if self._task.done():
            if self._rescue is not None:
                _drop(self._rescue_job, self._rescue)
            return self._outcome(self._task)
        _drop(self._job, self._task)
        return self._outcome(self._rescue)

    def hurry(self) -> None:
        """the loop needs the runtime: stop asking for a first plan, and move
        the build to the urgent helper, building it there again if the
        background helper already runs it."""
        self._job.abandon()
        # a runtime the loop made is built once, by its own job
        if (self._task.promote() or self._rescue is not None
                or self._job.existing is not None or not self._task.running_below()):
            return
        try:
            held = self._job.inputs.again()
        except RuntimeError:
            # the build let its pack go as it finished, so its outcome stands
            # and there is nothing left to build again.
            return
        self._rescue_job = _Job(self._job.factory, self._job.alliance,
                                self._job.policy, None, False, held,
                                self._job.live_start)
        self._rescue = _background.submit_urgent(self._rescue_job)

    def join(self) -> Warmed:
        """wait for the build and take it: for a loop that waits for what it
        needs (:func:`tempo._background.loop_waits`), and for tests."""
        self._job.abandon()
        if self._rescue is not None:
            _drop(self._rescue_job, self._rescue)
        try:
            self._task.join()
        except Exception:  # noqa: BLE001 - the job reports its own failure
            pass
        return self._outcome(self._task)

    def settle(self) -> Warmed:
        """wait for the build without hurrying it, and take it: a warm-up
        where the loop waits for what it needs, and tests. The calling thread
        runs a build no helper has started."""
        if self._rescue is not None:
            return self.join()
        try:
            self._task.join()
        except Exception:  # noqa: BLE001 - the job reports its own failure
            pass
        return self._outcome(self._task)

    def discard(self) -> None:
        """drop the build: queued work never runs, running work closes what it
        built."""
        _drop(self._job, self._task)
        if self._job.existing is not None and self._job.claim_existing():
            # the plan request never reached the runtime it was handed, so it
            # is closed here.
            owned = self._job.existing
            _background.release(owned.close)
        if self._rescue is not None:
            _drop(self._rescue_job, self._rescue)

    def ran_on_for_testing(self) -> Optional[threading.Thread]:
        """the thread that ran the build, or None while none has."""
        return self._job.ran_on

    @staticmethod
    def _outcome(finished: _background.Task) -> Warmed:
        try:
            return finished.result()
        except Exception as failure:  # noqa: BLE001 - the start reports it
            return Warmed(None, False, failure)
