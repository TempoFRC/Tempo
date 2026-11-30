"""every tunable setting of the config, given a plain number or a callable
through its public call, for the suites that hold them all to one contract."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Optional

from tempo.config import (
    LimitsConfigs, ModuleConfigs, ReplanningConfigs, TempoConfig, TerrainConfigs,
)
from tempo.types import PIDConstants

OFFSETS = ((0.279, 0.279), (0.279, -0.279), (-0.279, 0.279), (-0.279, -0.279))


class Motor:
    """a drive motor with every constant the core's drive model reads, so a
    supply limit reaches it."""

    nominalVoltage = 12.0

    def __init__(self, free_speed: float = 607.0, stall_torque: float = 9.37,
                 stall_current: float = 483.0, free_current: float = 2.0) -> None:
        self.freeSpeed = free_speed
        self.stallTorque = stall_torque
        self.stallCurrent = stall_current
        self.freeCurrent = free_current

    def withReduction(self, ratio: float) -> "Motor":
        return Motor(self.freeSpeed / ratio, self.stallTorque * ratio, self.stallCurrent,
                     self.freeCurrent)

    def torque(self, current: float) -> float:
        return self.stallTorque / self.stallCurrent * current


class Parts:
    """the groups of one swerve config, each changed by a setting under test."""

    def __init__(self, motor: Any = None) -> None:
        self.top = (TempoConfig().with_mass(54.0).with_module_offsets(*OFFSETS)
                    .with_frame(0.66, 0.66))
        self.module = (ModuleConfigs().wheel_radius(0.0508)
                       .motor(Motor() if motor is None else motor).ratio(6.75)
                       .cof(1.2).top_speed(4.3).stator_current_limit(60.0)
                       .supply_current_limit(50.0))
        self.limits = LimitsConfigs()
        self.replanning = ReplanningConfigs()
        self.terrain = TerrainConfigs().default_cap(2.0).cap("bumpRight", 1.5)

    def config(self) -> TempoConfig:
        return (self.top.with_module(self.module).with_limits(self.limits)
                .with_replanning(self.replanning).with_terrain(self.terrain))


class Entry:
    """a tunable value a test changes, with a bound getter that counts its reads."""

    def __init__(self, value: Any) -> None:
        self.value = value
        self.reads = 0
        self.raising = False

    def get(self) -> Any:
        self.reads += 1
        if self.raising:
            raise RuntimeError("dashboard offline")
        return self.value


#: each way a team hands Tempo a getter
KINDS = {"lambda": lambda entry: (lambda: entry.get()), "bound method": lambda entry: entry.get}


@dataclass(frozen=True)
class Tunable:
    """one tunable setting.

    :param name: the setting
    :param live: gives the setting a callable
    :param plain: gives the setting a plain value
    :param value: a value to start from
    :param changed: another value, which plans or follows differently
    :param invalid: an answer the setting refuses
    :param read: what a resolved config holds for the setting
    :param answer: what the callable answers for a value
    :param follower_gain: whether the value is a gain, which a running route takes
    :param crosses_terrain: whether only a route over terrain reads the value
    """

    name: str
    live: Callable[[Parts, Any], Any]
    plain: Callable[[Parts, float], Any]
    value: float
    changed: float
    invalid: Any
    read: Callable[[Any], Any]
    answer: Callable[[float], Any] = lambda number: number
    follower_gain: bool = False
    crosses_terrain: bool = False

    def __repr__(self) -> str:
        return self.name


def _same_call(name: str, call: Callable[[Parts, Any], Any], value: float, changed: float,
               invalid: Any, read: Callable[[Any], Any], **options: Any) -> Tunable:
    return Tunable(name, call, call, value, changed, invalid, read, **options)


def _tunable_pid(value: float) -> PIDConstants:
    return PIDConstants(value, 0.1, 0.2)


NAN = float("nan")

TUNABLES = (
    _same_call("with_pid translation", lambda p, v: p.top.with_pid(v, 4.0), 5.0, 7.0, NAN,
               lambda c: c.gains.kp_xy, follower_gain=True),
    _same_call("with_pid rotation", lambda p, v: p.top.with_pid(5.0, v), 4.0, 6.0, NAN,
               lambda c: c.gains.kp_theta, follower_gain=True),
    Tunable("with_tunable_pid translation",
            lambda p, s: p.top.with_tunable_pid(s, lambda: PIDConstants(4.0)),
            lambda p, v: p.top.with_pid(_tunable_pid(v), PIDConstants(4.0)),
            5.0, 7.0, PIDConstants(NAN), lambda c: c.gains.kp_xy, _tunable_pid,
            follower_gain=True),
    Tunable("with_tunable_pid rotation",
            lambda p, s: p.top.with_tunable_pid(lambda: PIDConstants(5.0), s),
            lambda p, v: p.top.with_pid(PIDConstants(5.0), _tunable_pid(v)),
            4.0, 6.0, PIDConstants(NAN), lambda c: c.gains.kp_theta, _tunable_pid,
            follower_gain=True),
    _same_call("with_tolerance translation", lambda p, v: p.top.with_tolerance(v, 0.05),
               0.08, 0.12, -1.0, lambda c: c.default_translation_tolerance_m),
    _same_call("with_tolerance rotation", lambda p, v: p.top.with_tolerance(0.05, v),
               0.06, 0.09, -1.0, lambda c: c.default_rotation_tolerance_rad),
    _same_call("with_lag", lambda p, v: p.top.with_lag(v), 0.03, 0.05, -1.0,
               lambda c: c.follower_latency_s),
    _same_call("with_obstacle_margin", lambda p, v: p.top.with_obstacle_margin(v),
               0.08, 0.15, -1.0, lambda c: c.obstacle_margin_m),
    _same_call("cof", lambda p, v: p.module.cof(v), 1.2, 0.9, 0.0,
               lambda c: c.module_config.wheel_cof),
    _same_call("top_speed", lambda p, v: p.module.top_speed(v), 4.3, 4.2, -1.0,
               lambda c: c.module_config.max_drive_speed_mps),
    _same_call("stator_current_limit", lambda p, v: p.module.stator_current_limit(v),
               60.0, 45.0, 0.0, lambda c: c.module_config.drive_current_limit_a),
    _same_call("supply_current_limit", lambda p, v: p.module.supply_current_limit(v),
               50.0, 20.0, -1.0, lambda c: c.module_config.supply_current_limit_a),
    _same_call("max_velocity", lambda p, v: p.limits.max_velocity(v), 3.5, 3.0, 0.0,
               lambda c: c.constraints.max_velocity_mps),
    _same_call("max_acceleration", lambda p, v: p.limits.max_acceleration(v), 4.0, 3.0, 0.0,
               lambda c: c.constraints.max_acceleration_mps2),
    _same_call("max_centripetal",
               lambda p, v: p.limits.max_acceleration(4.0).max_centripetal(v),
               5.0, 3.5, -1.0, lambda c: c.constraints.max_centripetal_mps2),
    _same_call("max_angular_velocity", lambda p, v: p.limits.max_angular_velocity(v),
               6.0, 4.0, -1.0, lambda c: c.max_angular_velocity_radps),
    _same_call("max_angular_acceleration", lambda p, v: p.limits.max_angular_acceleration(v),
               15.0, 10.0, -1.0, lambda c: c.max_angular_acceleration_radps2),
    _same_call("drift", lambda p, v: p.replanning.drift(v), 0.3, 0.45, 0.0,
               lambda c: c.replan_settings.tracking_error_threshold_m),
    _same_call("rate", lambda p, v: p.replanning.rate(v), 8.0, 4.0, 0.0,
               lambda c: c.replan_settings.min_interval_s),
    _same_call("blend", lambda p, v: p.replanning.blend(v), 0.2, 0.4, -1.0,
               lambda c: c.replan_settings.blend_duration_s),
    _same_call("default_cap", lambda p, v: p.terrain.default_cap(v), 2.0, 1.0, NAN,
               lambda c: c.terrain.default_cap_mps, crosses_terrain=True),
    _same_call("cap", lambda p, v: p.terrain.cap("bumpLeft", v), 1.5, 0.8, NAN,
               lambda c: c.terrain.per_id_caps["bumpLeft"], crosses_terrain=True),
)

#: the settings a route is built with, which a running route does not change
PLANNING = tuple(tunable for tunable in TUNABLES if not tunable.follower_gain)


def state_everything(parts: Parts, given: Callable[[float], Any]) -> None:
    """state every numeric setting at once, each as ``given`` turns its number."""
    parts.top.with_pid(given(5.0), given(4.0)).with_tolerance(given(0.08), given(0.06))
    parts.top.with_lag(given(0.03)).with_obstacle_margin(given(0.08))
    parts.module.cof(given(1.2)).top_speed(given(4.3))
    parts.module.stator_current_limit(given(60.0)).supply_current_limit(given(50.0))
    parts.limits.max_velocity(given(3.5)).max_acceleration(given(4.0))
    parts.limits.max_centripetal(given(5.0)).max_angular_velocity(given(6.0))
    parts.limits.max_angular_acceleration(given(15.0))
    parts.replanning.drift(given(0.3)).rate(given(8.0)).blend(given(0.2))
    parts.terrain.default_cap(given(2.0)).cap("bumpLeft", given(1.5))


def live_parts(tunable: Tunable, entry: Entry, kind: str = "bound method",
               motor: Any = None) -> Parts:
    parts = Parts(motor)
    tunable.live(parts, KINDS[kind](entry))
    return parts


def plain_parts(tunable: Tunable, number: Optional[float] = None, motor: Any = None) -> Parts:
    parts = Parts(motor)
    tunable.plain(parts, tunable.value if number is None else number)
    return parts
