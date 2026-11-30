"""Pose sampling bounds must agree with the native output capacity."""

import ctypes
import math
import operator

import pytest

from .conftest import requires_native


CAP = 65_536
COUNTS = (-2**31, -1, 0, 1, 2, 50, 250, CAP, CAP + 1, 1_000_000,
          1_431_655_766, 2**32, 10**100)


class IndexedCount:
    def __index__(self):
        return 50

    def __lt__(self, other):
        return 50 < other

    def __gt__(self, other):
        return 50 > other

    def __mul__(self, other):
        return 50 * other

    def __rmul__(self, other):
        return other * 50


@requires_native
@pytest.mark.parametrize("count", (*COUNTS, IndexedCount()))
@pytest.mark.parametrize("kind", ("replanner", "auto"))
def test_extreme_counts_are_bounded_before_allocation(monkeypatch, count, kind):
    from tempo import _native_auto, replanner

    module = replanner if kind == "replanner" else _native_auto
    requested = max(2 if kind == "replanner" else 0, min(CAP, operator.index(count)))
    allocated = []
    called = []
    real_double = ctypes.c_double

    class CheckedDouble:
        def __mul__(self, size):
            allocated.append(size)
            assert size == 3 * max(1, requested)
            return real_double * size

    class CheckedCtypes:
        c_double = CheckedDouble()

        @staticmethod
        def POINTER(_):
            return ctypes.POINTER(real_double)

        @staticmethod
        def cast(value, pointer):
            return ctypes.cast(value, pointer)

    def capture(handle, native_count, output):
        called.append(native_count)
        assert native_count == requested
        return 0

    monkeypatch.setattr(module, "ctypes", CheckedCtypes)
    monkeypatch.setattr(module._lib, f"tempo_{kind}_planned_poses", capture)
    if kind == "replanner":
        sampler = replanner.Replanner.__new__(replanner.Replanner)
        sampler._handle = 1
        sampler._force_handle = 0
    else:
        sampler = _native_auto.NativeAutoRuntime.__new__(_native_auto.NativeAutoRuntime)
        sampler._ptr = 1
        sampler._closed = False
    try:
        assert sampler.planned_poses(count) == []
        assert allocated == [3 * max(1, requested)]
        assert called == [requested]
    finally:
        if kind == "replanner":
            sampler._handle = 0
        else:
            sampler._closed = True


@requires_native
@pytest.mark.parametrize("kind", ("replanner", "auto"))
@pytest.mark.parametrize("count", (-math.inf, -1.0, 0.0, 1.0, 2.0, 2.5,
                                    65_537.0, math.inf, math.nan))
def test_noninteger_counts_preserve_the_minimum_contract(monkeypatch, kind, count):
    from tempo import _native_auto, replanner

    module = replanner if kind == "replanner" else _native_auto
    called = []

    def capture(handle, native_count, output):
        called.append(native_count)
        return 0

    monkeypatch.setattr(module._lib, f"tempo_{kind}_planned_poses", capture)
    if kind == "replanner":
        sampler = replanner.Replanner.__new__(replanner.Replanner)
        sampler._handle = 1
        sampler._force_handle = 0
    else:
        sampler = _native_auto.NativeAutoRuntime.__new__(_native_auto.NativeAutoRuntime)
        sampler._ptr = 1
        sampler._closed = False
    try:
        if kind == "replanner" and (count <= 2 or math.isnan(count)):
            assert sampler.planned_poses(count) == []
            assert called == [2]
        else:
            with pytest.raises(TypeError):
                sampler.planned_poses(count)
            assert called == []
    finally:
        if kind == "replanner":
            sampler._handle = 0
        else:
            sampler._closed = True


@requires_native
@pytest.mark.parametrize("kind", ("replanner", "auto"))
def test_samples_match_native_and_keep_independent_results(minimal_pack, kind):
    from tempo._native import _lib
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance
    from tempo.composer import Composer
    from tempo.replanner import Replanner
    from tempo.types import TempoException
    from tempo._geometry import _Point, _Pose, as_pose, out_pose
    from .test_replanner import _config

    start = _Pose(2.0, 5.0, 0.3)
    if kind == "replanner":
        owner = Replanner.build(minimal_pack, _config(), Alliance.NEUTRAL,
                                HeadingSpec.hold(0.3), start, _Point(10.0, 7.0), 0.0)
        sample = lambda count: [as_pose(p) for p in owner.planned_poses(count)]
        handle = owner._handle
    else:
        route = (Composer.start_at(start).origin_alliance(Alliance.NEUTRAL)
                 .to(_Point(10.0, 7.0)))
        owner = route._new_runtime(route._freeze())
        sample = owner._planned_poses
        assert sample(50) == []
        owner.tick(start, 0.0)
        handle = owner._native_rt._ptr
    native = getattr(_lib, f"tempo_{kind}_planned_poses")
    try:
        first = sample(50)
        snapshot = first.copy()
        assert len(first) == 50
        for count in (-1, 0, 1, 2, 50, 250, CAP, CAP + 1):
            requested = max(2 if kind == "replanner" else 0, min(CAP, count))
            output = (ctypes.c_double * (3 * max(1, requested)))()
            actual = native(handle, requested, output)
            expected = [_Pose(*output[3 * i:3 * i + 3]) for i in range(actual)]
            if kind == "replanner":
                # the public copy's heading: a RobotPy 2027 Rotation2d keeps
                # only cos and sin, and reads radians back through atan2.
                expected = [as_pose(out_pose(p)) for p in expected]
            poses = sample(count)
            assert poses == expected
            assert len(poses) == requested
            assert poses is not first
            if poses:
                poses[0] = _Pose(-1.0, -2.0, -3.0)
            assert first == snapshot
        if kind == "auto":
            owner.cancel()
            assert sample(50) == []
        owner.close()
        if kind == "replanner":
            with pytest.raises(TempoException, match="closed"):
                sample(CAP + 1)
        else:
            assert sample(CAP + 1) == []
        assert first == snapshot
    finally:
        owner.close()
