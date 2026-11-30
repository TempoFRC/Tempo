import math

from .control_law import ControlContext, _lifecycle
from .types import TempoException
from ._geometry import _Pose, _Speeds, as_speeds, out_pose, out_speeds


class ControlSession:
    """Owns one initialized controller for a driving leg."""

    def __init__(self):
        self.follower = None
        self.leg = -1
        self.revision = 0
        self.last_time = 0.0
        self.paused = False
        self._epoch = 0

    def compute(self, control, leg, pose, now_s, elapsed_s, suggested, reference, status):
        if self.follower is not None and self.leg != leg:
            self.end(False)
        if status < 0:
            raise TempoException("custom-control reference unavailable")
        if status == 0:
            self.paused = True
            return _Speeds(0, 0, 0)
        # a stop of the core's own, within the leg's limits, with no reference to track
        if status == 3:
            self.paused = True
            return suggested
        first = self.follower is None
        reset = (first or self.paused or self.revision != reference[6]
                 or now_s <= self.last_time or now_s - self.last_time > 5.0)
        ctx = ControlContext(
            out_pose(pose), out_pose(_Pose(*reference[:3])), reference[3], reference[4],
            out_speeds(suggested),
            elapsed_s, now_s, 0.0 if reset else now_s - self.last_time, reference[5])
        if first:
            epoch = self._epoch
            acquired = control.hook
            if epoch != self._epoch:
                _lifecycle(acquired, "end", True)
                return _Speeds.ZERO
            self.follower = acquired
            self.leg = leg
        self.revision = reference[6]
        self.last_time = now_s
        self.paused = False
        active = self.follower
        if first:
            _lifecycle(active, "initialize", ctx)
        elif reset:
            _lifecycle(active, "reset", ctx)
        if active is not self.follower:
            return _Speeds.ZERO
        cmd = active(ctx)
        if active is not self.follower:
            return _Speeds.ZERO
        if cmd is None:
            return _Speeds(0, 0, 0)
        try:
            cmd = as_speeds(cmd)
        except TypeError:
            cmd = None
        if cmd is None or not all(math.isfinite(v) for v in
                                  (cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps)):
            raise ValueError("custom controller must return finite robot-relative speeds")
        return _Speeds(0, 0, cmd.omega_rad_ps) if status == 2 else cmd

    def end(self, interrupted):
        self._epoch += 1
        ended = self.follower
        self.follower = None
        self.leg = -1
        self.paused = False
        _lifecycle(ended, "end", interrupted)
