"""wpimath geometry converts to Tempo's private values bit for bit, and the
public API answers in wpimath types.

The cases are tests/fixtures/api/wpilibGeometry.json, which Java and C++ read
too: x, y and every speed component keep their bits, and a heading converts to
wrappedBits, the core's wrap_pi of the input. robotpy 2026's Rotation2d keeps
the radians it was built from, so each wpimath heading reads back headingBits
unchanged; a season whose Rotation2d keeps only its sine and cosine reads a
heading back through atan2, and its cases compare against the wrap of that
reading. Without robotpy the plain-number forms the API documents carry the
same cases, and the outputs are the private values, read through the same
X()/Y()/rotation() methods.
"""

from __future__ import annotations

import json
import struct
from pathlib import Path

import pytest

from tempo import Composer
from tempo._geometry import _Point, _Pose, _Speeds, _wrap_pi, as_pose, as_speeds, out_pose, out_point, \
    out_speeds, wpimath

_FIXTURE = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api" / "wpilibGeometry.json"
_CASES = json.loads(_FIXTURE.read_text(encoding="utf-8"))


def _bits(value: float) -> str:
    return struct.pack(">d", value).hex()


@pytest.fixture(autouse=True)
def _config(monkeypatch):
    from tempo import Tempo
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

    config = _ResolvedConfig(
        ReplanSettings.defaults(),
        TrajectoryConstraints(5.0, 6.0, 7.0),
        FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        0.4,
    )
    class Pack:
        @staticmethod
        def _default_avoid_mask_value():
            return 0

    # Committing a leg resolves Speed.FULL against the active config.
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: Pack()))


def _pose_inputs(case):
    """every public spelling of the case's pose this interpreter can build."""
    x, y, h = case["xM"], case["yM"], case["headingRad"]
    forms = [(x, y, h)]
    w = wpimath()
    if w is not None:
        forms.append(w.Pose2d(x, y, w.Rotation2d(h)))
    return forms


def _expected_heading_bits(pose, case):
    """wrappedBits, or the wrap of what a Rotation2d reports when it does not
    keep the radians it was built from."""
    if isinstance(pose, tuple):
        return case["wrappedBits"]
    reported = pose.rotation().radians()
    if _bits(reported) == case["headingBits"]:
        return case["wrappedBits"]
    return _bits(_wrap_pi(reported))


@pytest.mark.parametrize("case", _CASES["poses"], ids=lambda c: c["headingBits"])
def test_a_start_pose_reaches_the_route_with_its_exact_bits(case):
    for pose in _pose_inputs(case):
        start = Composer.start_at(pose)._start_pose
        assert (_bits(start.x_m), _bits(start.y_m), _bits(start.heading_rad)) == (
            case["xBits"], case["yBits"], _expected_heading_bits(pose, case)), pose
    numeric = Composer.start_at(case["xM"], case["yM"], case["headingRad"])._start_pose
    assert _bits(numeric.heading_rad) == case["wrappedBits"]


@pytest.mark.parametrize("case", _CASES["poses"], ids=lambda c: c["headingBits"])
def test_a_pose_output_carries_the_internal_bits(case):
    internal = as_pose((case["xM"], case["yM"], case["headingRad"]))
    public = out_pose(internal)
    assert (_bits(public.x), _bits(public.y)) == (case["xBits"], case["yBits"])
    keeps = wpimath() is None or _bits(wpimath().Rotation2d(internal.heading_rad).radians()) == \
        _bits(internal.heading_rad)
    if keeps:
        assert _bits(public.rotation().radians()) == case["wrappedBits"]
        assert as_pose(public) == internal


@pytest.mark.parametrize("case", _CASES["points"], ids=lambda c: c["xBits"] + c["yBits"])
def test_a_point_converts_both_ways_with_its_exact_bits(case):
    x, y = case["xM"], case["yM"]
    inputs = [(x, y)]
    w = wpimath()
    if w is not None:
        inputs.append(w.Translation2d(x, y))
    for value in inputs:
        runtime = Composer.start_at((0.0, 0.0, 0.0)).to(value)._new_runtime_for_testing()
        target = runtime._segments_view()[0].target
        runtime.close()
        assert (_bits(target.x_m), _bits(target.y_m)) == (case["xBits"], case["yBits"]), value
        public = out_point(target)
        assert (_bits(public.x), _bits(public.y)) == (case["xBits"], case["yBits"])


@pytest.mark.parametrize("case", _CASES["speeds"], ids=lambda c: c["vxBits"] + c["omegaBits"])
def test_speeds_convert_both_ways_with_their_exact_bits(case):
    vx, vy, omega = case["vxMps"], case["vyMps"], case["omegaRadPerSec"]
    expected = (case["vxBits"], case["vyBits"], case["omegaBits"])
    inputs = [(vx, vy, omega)]
    w = wpimath()
    if w is not None:
        inputs.append(w.ChassisSpeeds(vx, vy, omega))
    for value in inputs:
        internal = as_speeds(value)
        assert (_bits(internal.vx_mps), _bits(internal.vy_mps),
                _bits(internal.omega_rad_ps)) == expected
        public = out_speeds(internal)
        assert (_bits(public.vx), _bits(public.vy), _bits(public.omega)) == expected


def test_outputs_are_wpimath_types_when_robotpy_is_installed():
    w = wpimath()
    pose, point, speeds = out_pose(_Pose(1, 2, 0.5)), out_point(_Point(1, 2)), out_speeds(
        _Speeds(1, 2, 3))
    if w is None:
        assert (type(pose), type(point), type(speeds)) == (_Pose, _Point, _Speeds)
    else:
        assert isinstance(pose, w.Pose2d)
        assert isinstance(point, w.Translation2d)
        assert isinstance(speeds, w.ChassisSpeeds)
    auto = Composer.start_at(1.0, 2.0, 0.5).to(3.0, 4.0)._new_runtime_for_testing()
    try:
        start = auto.start_pose
        assert isinstance(start, _Pose if w is None else w.Pose2d)
        assert (start.x, start.y, start.rotation().radians()) == (1.0, 2.0, 0.5)
    finally:
        auto.close()


def test_start_at_numbers_need_all_three():
    with pytest.raises(TypeError, match="x, y, heading_rad"):
        Composer.start_at(1.0, 2.0)


def test_the_fallback_answers_the_reads_wpimath_answers():
    pose, point = _Pose(1.5, -2.0, 0.25), _Point(3.0, 4.0)
    assert (pose.x, pose.y, pose.x, pose.y) == (1.5, -2.0, 1.5, -2.0)
    assert (point.x, point.y, point.norm()) == (3.0, 4.0, 5.0)
    assert point.angle().radians() == pytest.approx(0.9272952180016122)
    w = wpimath()
    if w is not None:
        real_pose, real_point = out_pose(pose), out_point(point)
        assert (real_pose.x, real_pose.y) == (pose.x, pose.y)
        assert (real_point.x, real_point.y, real_point.norm()) == (point.x, point.y, point.norm())
        assert real_point.angle().radians() == pytest.approx(point.angle().radians())
