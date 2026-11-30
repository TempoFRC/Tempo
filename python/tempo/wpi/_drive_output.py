"""Command history shared by routes on one drivetrain binding."""

import ctypes
import math

from .._geometry import _Speeds, as_speeds, out_speeds


class DriveOutput:
    def __init__(self, output):
        self.output = output
        self.last = None

    @staticmethod
    def wrap(output):
        return output if isinstance(output, DriveOutput) else DriveOutput(output)

    def __call__(self, command):
        snapshot = as_speeds(command)
        self.output(command)
        self.last = snapshot

    def send(self, command, speeds):
        """drive ``command``, the WPILib form of the private ``speeds``, and
        record ``speeds``: what ``__call__`` records for it, without reading
        the WPILib object back."""
        self.output(command)
        self.last = speeds


class BuildBrake:
    def __init__(self):
        self.history = (ctypes.c_double * 10)(*[math.nan] * 10)
        self.output = (ctypes.c_double * 3)()

    def step(self, now, heading, motion, constraints, config, track_width):
        from .. import _angular_defaults
        from .._native import _lib, last_error

        alpha = _angular_defaults.acceleration_radps2(config)
        leg_alpha = constraints.max_angular_acceleration_rad_s2
        if leg_alpha > 0.0:
            # the leg's limit and the stated cap, each within the
            # drivetrain's ceiling; the cap routes run under already is
            from .._route_config import config_handle
            leg_alpha = min(leg_alpha, config_handle(config).angular_ceilings()[1])
            stated = config.max_angular_acceleration_radps2
            alpha = min(alpha, leg_alpha) if 0.0 < stated < math.inf else leg_alpha
        mecanum = track_width == 0.0 and config.drivetrain_type == "mecanum"
        if track_width > 0.0:
            alpha = 0.0
        acceleration = constraints.max_acceleration_mps2
        try:
            # a leg's limit lowers the drivetrain's Speed.FULL and never raises
            # it, as the core plans it; a drive that gives no FULL lowers nothing
            from ..speed import Speed
            acceleration = min(acceleration, Speed.FULL.of(config).max_acceleration_mps2)
        except (ValueError, RuntimeError):
            pass
        limits = (ctypes.c_double * 5)(
            acceleration, alpha,
            (config.mecanum.strafe_efficiency if config.mecanum else 0.8) if mecanum else 0.0,
            _angular_defaults.drive_radius_m(config) if mecanum else 0.0,
            track_width)
        source = (ctypes.c_double * 3)(
            motion.vx_mps, motion.vy_mps, motion.omega_rad_ps)
        if _lib.tempo_brake_output_v1(now, heading, source, limits, self.history, self.output) < 0:
            raise RuntimeError(last_error())
        return out_speeds(_Speeds(*self.output))
