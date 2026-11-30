"""the host angle wrap is the core's wrap_pi: an angle already in [-pi, pi]
comes back unchanged, and any other finite angle takes math.fmod by 2 pi and
one correction, as the Java and C++ Mirroring wraps do. The atan2 round trip
moves many of these angles by an ulp, so each case first checks that it is
one of those."""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path

from tempo._mirroring import Mirroring
from tempo._aim import Aim
from tempo.aim_evaluator import AimEvaluator
from tempo.types import _wrap_pi
from tempo._geometry import _Point, _Pose

_TABLE = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api" / "mirroredHeadings.json"


def _bits(hex_bits: str) -> float:
    return struct.unpack(">d", bytes.fromhex(hex_bits))[0]


def _round_trip(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def test_an_in_range_angle_comes_back_unchanged():
    assert _round_trip(0.1) != 0.1, "the premise: atan2 moves this angle"
    assert _wrap_pi(0.1) == 0.1
    assert _Pose(0.0, 0.0, 0.1).heading_rad == 0.1
    assert _wrap_pi(math.pi) == math.pi
    assert _wrap_pi(-math.pi) == -math.pi


def test_a_flipped_heading_in_range_comes_back_as_computed():
    rad = -2.193243390238891
    flipped = rad + math.pi
    assert _round_trip(flipped) != flipped, "the premise: atan2 moves this heading"
    assert Mirroring.flip_heading(rad) == flipped


def test_an_angle_out_of_range_still_wraps():
    assert math.isclose(_wrap_pi(3.0 * math.pi / 2.0), -math.pi / 2.0, abs_tol=1e-15)
    assert math.isnan(_wrap_pi(math.nan))


def test_every_flip_in_the_shared_table_returns_the_cores_bits():
    """the core, Java and C++ suites read the same table; a pose flip agrees
    wherever the pose keeps its heading as given."""
    cases = json.loads(_TABLE.read_text(encoding="utf-8"))["cases"]
    moved = 0
    for case in cases:
        heading = _bits(case["headingBits"])
        expected = _bits(case["flippedBits"])
        flipped = Mirroring.flip_heading(heading, case["symmetry"])
        assert struct.pack(">d", flipped) == struct.pack(">d", expected), (case, flipped)
        if abs(heading) <= math.pi:
            pose = Mirroring.flip_pose(_Pose(0.0, 0.0, heading), _Point(8.27, 4.035),
                                       case["symmetry"])
            assert pose.heading_rad == expected, case
        unwrapped = math.pi - heading if case["symmetry"] == 1 else heading + math.pi
        moved += _round_trip(unwrapped) != expected
    assert moved > 0, "the premise: the atan2 round trip misses some of these"


def test_a_slew_across_pi_wraps_as_the_core_does():
    """from 3.1 rad toward -3.1 rad at 2.5 rad/s, one 20 ms tick moves 0.05 rad
    to 3.15 rad, which wraps to -3.1331853071795863; the atan2 round trip lands
    an ulp away."""
    wrapped = _bits("c00910c3755526fd")
    assert _round_trip(3.1 + 2.5 * 0.02) != wrapped, "the premise: atan2 moves this heading"
    target = [3.1]
    evaluator = AimEvaluator([Aim.heading(lambda: target[0]).turning_at(2.5)], None,
                             _Point(0.0, 0.0), _Point(10.0, 0.0))
    pose = _Pose(1.0, 0.0, 0.0)
    assert evaluator.override_rad(pose, 0.0) == 3.1
    target[0] = -3.1
    assert evaluator.override_rad(pose, 0.02) == wrapped
