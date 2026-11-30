"""
TempoSimulator: drive a simulated robot through a Tempo trajectory and record
every tick, without a real robot or the WPILib simulator.

Python port of the Java ``com.tempo.internal.sim.TempoSimulator``; same 50 Hz integrator,
same deterministic drift model (seed 42), same CSV columns.

physics model: each tick, integrate the commanded robot-frame chassis speeds
forward in time with the core's sim physics step (see ``_Chassis``). Optional
Gaussian drift models real-world error; with drift at 0 the robot tracks the
plan exactly and the replanner never triggers.

Example::

    Tempo.configure(tempo_config)  # tests install a code pack first when needed
    sim = TempoSimulator(Pose2d(1.5, 4.0, Rotation2d(0.0)), Translation2d(8.5, 4.0), Alliance.BLUE)
    sim.run()
    sim.write_csv("sim-output.csv")
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, List, Optional

from .._geometry import _Pose, _Point, _Speeds, as_point, as_pose
from .._heading_spec import HeadingSpec
from ..alliance import Alliance

_TICK_S = 0.02          # 50 Hz
_MAX_DURATION_S = 30.0  # safety cap


@dataclass(frozen=True)
class Frame:
    """one recorded tick."""

    time_s: float
    actual_pose: _Pose
    command: _Speeds
    tracking_error_m: float
    complete: bool


@dataclass(frozen=True)
class Shove:
    """a one-time positional disturbance ("kick") injected during :meth:`run`.

    on the first tick at or after ``at_time_s``, ``(dx_m, dy_m)`` is added to
    the simulated field-frame pose, modeling a defender bump or wheel slip so
    the replanner's recovery can be observed.
    """

    at_time_s: float
    dx_m: float
    dy_m: float


def _require(v: float, name: str) -> None:
    """Raise ValueError if v is negative or non-finite."""
    if v < 0 or not math.isfinite(v):
        raise ValueError(f"{name} must be finite and >= 0; got {v}")


@dataclass(frozen=True)
class Realism:
    """Realism config for :class:`TempoSimulator`. ``none()`` (the default) reproduces the
    perfect integrator exactly; each wither returns a new instance. The seed wither is
    ``with_seed``, since ``seed`` is the dataclass field name."""

    motor_lag_tau_s: float = 0.0
    accel_limit_mps2: float = 0.0
    odom_sigma_xy_m: float = 0.0
    odom_sigma_theta_rad: float = 0.0
    loop_jitter_sigma_s: float = 0.0
    seed: int = 42

    @classmethod
    def none(cls) -> "Realism":
        return cls()

    @classmethod
    def typical(cls) -> "Realism":
        return (
            cls()
            .motor_lag_tau(0.10)
            .accel_limit(6.0)
            .odometry_noise(0.002, 0.001)
            .loop_jitter(0.002)
        )

    def motor_lag_tau(self, tau_s: float) -> "Realism":
        _require(tau_s, "motor_lag_tau")
        return replace(self, motor_lag_tau_s=tau_s)

    def accel_limit(self, mps2: float) -> "Realism":
        _require(mps2, "accel_limit")
        return replace(self, accel_limit_mps2=mps2)

    def odometry_noise(self, sigma_xy_m: float, sigma_theta_rad: float) -> "Realism":
        _require(sigma_xy_m, "odometry_noise sigma_xy")
        _require(sigma_theta_rad, "odometry_noise sigma_theta")
        return replace(self, odom_sigma_xy_m=sigma_xy_m, odom_sigma_theta_rad=sigma_theta_rad)

    def loop_jitter(self, sigma_s: float) -> "Realism":
        _require(sigma_s, "loop_jitter")
        return replace(self, loop_jitter_sigma_s=sigma_s)

    def with_seed(self, seed: int) -> "Realism":
        return replace(self, seed=seed)


class _Chassis:
    """the simulated chassis between ticks: its achieved field-frame velocity and turn rate.

    each :meth:`step` is the core's sim physics step (``rust/core/src/sim_physics.rs``):
    the robot-frame command turns into the field frame at the heading the tick starts
    from, the first-order motor lag and the acceleration clamp act on that field-frame
    velocity, and a non-finite command component is a stop on its axis. A robot spinning
    while it holds a constant field velocity is therefore not accelerating. The caller
    integrates the pose with forward Euler from ``vx``, ``vy`` and ``omega``.
    """

    __slots__ = ("vx", "vy", "omega")

    def __init__(self) -> None:
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0

    def step(
        self,
        cmd_vx: float,
        cmd_vy: float,
        cmd_omega: float,
        heading_rad: float,
        dt: float,
        motor_lag_tau_s: float,
        accel_limit_mps2: float,
    ) -> None:
        robot_vx = cmd_vx if math.isfinite(cmd_vx) else 0.0
        robot_vy = cmd_vy if math.isfinite(cmd_vy) else 0.0
        turn = cmd_omega if math.isfinite(cmd_omega) else 0.0
        cos = math.cos(heading_rad)
        sin = math.sin(heading_rad)
        field_vx = robot_vx * cos - robot_vy * sin
        field_vy = robot_vx * sin + robot_vy * cos

        prev_vx, prev_vy = self.vx, self.vy
        if motor_lag_tau_s > 0:
            alpha = 1.0 - math.exp(-dt / motor_lag_tau_s)
            self.vx += (field_vx - self.vx) * alpha
            self.vy += (field_vy - self.vy) * alpha
            self.omega += (turn - self.omega) * alpha
        else:
            self.vx = field_vx
            self.vy = field_vy
            self.omega = turn

        if accel_limit_mps2 > 0:
            dvx, dvy = self.vx - prev_vx, self.vy - prev_vy
            dv = math.hypot(dvx, dvy)
            max_dv = accel_limit_mps2 * dt
            if dv > max_dv:
                k = max_dv / dv
                self.vx = prev_vx + dvx * k
                self.vy = prev_vy + dvy * k


class TempoSimulator:
    """Offline 50 Hz integrator for visualizing what Tempo plans."""

    def __init__(
        self,
        start_pose: Any,
        end_point: Any,
        alliance: Alliance,
        rotation: Optional[object] = None,
        drift_stdev_per_tick_m: float = 0.0,
        shove: Optional[Shove] = None,
    ) -> None:
        """
        :param rotation: The :class:`HeadingSpec` heading profile (defaults
            to holding the start pose heading).
        :param drift_stdev_per_tick_m: Gaussian noise stdev per tick. Typical
            real-world drift is 0.002 to 0.01; 0 means a perfect simulated robot.
        :param shove: One-time positional disturbance injected mid-run, or
            ``None`` for none. Exercises replanner recovery.
        """
        start_pose = as_pose(start_pose, "start pose")
        self._start_pose = start_pose
        self._end_point = as_point(end_point, "end point")
        self._alliance = alliance
        self._rotation = rotation if rotation is not None else HeadingSpec.hold(start_pose.heading_rad)
        self._drift_stdev_per_tick_m = drift_stdev_per_tick_m
        self._shove = shove
        self._frames: List[Frame] = []
        self._realism: Realism = Realism.none()
        self._final_true_pose: Optional[_Pose] = None

    def with_realism(self, realism: Realism) -> "TempoSimulator":
        """enable realism effects for the next :meth:`run`. Fluent; default is ``none()``."""
        if realism is None:
            raise ValueError("realism must not be None")
        self._realism = realism
        return self

    def true_pose(self) -> _Pose:
        """final noise-free (physical) pose after :meth:`run`; equals ``final_pose()`` in
        perfect mode."""
        return self._final_true_pose if self._final_true_pose is not None else self._start_pose

    def run(self) -> None:
        """tick the replanner at 50 Hz (jittered if realism enables it), integrate
        commanded speeds, record one frame per tick. Stops when the replanner
        reports complete or at 30 s."""
        from ..replanner import Replanner
        from ..tempo_facade import Tempo

        self._frames.clear()
        rng = random.Random(42)  # legacy drift stream (sequence preserved)
        realism = self._realism
        realism_rng = random.Random(realism.seed)

        with Replanner.build(
            Tempo.pack(), Tempo.config(), self._alliance, self._rotation,
            self._start_pose, self._end_point, 0.0
        ) as replanner:
            true_pose = self._start_pose
            odom_dx = odom_dy = odom_dh = 0.0
            chassis = _Chassis()
            t = 0.0
            shoved = False
            while t <= _MAX_DURATION_S:
                reported = _Pose(
                    true_pose.x_m + odom_dx,
                    true_pose.y_m + odom_dy,
                    true_pose.heading_rad + odom_dh,
                )
                track_err = replanner.tracking_error_m(reported, t)
                cmd = replanner._tick(reported, t)
                complete = replanner.is_complete(t)

                self._frames.append(Frame(t, reported, cmd, track_err, complete))
                if complete:
                    break

                dt = _TICK_S
                if realism.loop_jitter_sigma_s > 0:
                    dt = max(
                        0.005,
                        _TICK_S + realism_rng.gauss(0.0, 1.0) * realism.loop_jitter_sigma_s,
                    )

                chassis.step(
                    cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps, true_pose.heading_rad,
                    dt, realism.motor_lag_tau_s, realism.accel_limit_mps2,
                )

                new_x = (
                    true_pose.x_m + chassis.vx * dt + rng.gauss(0.0, 1.0) * self._drift_stdev_per_tick_m
                )
                new_y = (
                    true_pose.y_m + chassis.vy * dt + rng.gauss(0.0, 1.0) * self._drift_stdev_per_tick_m
                )
                new_h = true_pose.heading_rad + chassis.omega * dt

                # apply the one-time shove at its trigger time.
                if self._shove is not None and not shoved and t >= self._shove.at_time_s:
                    new_x += self._shove.dx_m
                    new_y += self._shove.dy_m
                    shoved = True

                true_pose = _Pose(new_x, new_y, new_h)

                if realism.odom_sigma_xy_m > 0 or realism.odom_sigma_theta_rad > 0:
                    odom_dx += realism_rng.gauss(0.0, 1.0) * realism.odom_sigma_xy_m
                    odom_dy += realism_rng.gauss(0.0, 1.0) * realism.odom_sigma_xy_m
                    odom_dh += realism_rng.gauss(0.0, 1.0) * realism.odom_sigma_theta_rad

                t += dt

            self._final_true_pose = true_pose

    # queries

    def frames(self) -> List[Frame]:
        """Frames recorded during the last :meth:`run`."""
        return list(self._frames)

    def duration_s(self) -> float:
        return self._frames[-1].time_s if self._frames else 0.0

    def final_pose(self) -> _Pose:
        return self._frames[-1].actual_pose if self._frames else self._start_pose

    def max_tracking_error_m(self) -> float:
        return max((f.tracking_error_m for f in self._frames), default=0.0)

    def write_csv(self, path: "str | Path") -> None:
        """write recorded frames as CSV (time_s, actual_x/y/h, commanded
        vx/vy/omega, tracking_error, complete)."""
        lines = [
            "time_s,actual_x,actual_y,actual_h,commanded_vx,commanded_vy,"
            "commanded_omega,tracking_error,complete"
        ]
        for f in self._frames:
            lines.append(
                f"{f.time_s:.4f},{f.actual_pose.x_m:.4f},{f.actual_pose.y_m:.4f},"
                f"{f.actual_pose.heading_rad:.4f},{f.command.vx_mps:.4f},"
                f"{f.command.vy_mps:.4f},{f.command.omega_rad_ps:.4f},"
                f"{f.tracking_error_m:.4f},{1 if f.complete else 0}"
            )
        Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")
