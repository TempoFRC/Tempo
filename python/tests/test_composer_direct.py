import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import commands2
import pytest

from tempo import Alliance, Composer, Setlist, Tempo
from tempo._geometry import _Point, _Pose, as_pose


@pytest.fixture(autouse=True)
def _pack(monkeypatch):
    class Pack:
        @staticmethod
        def _default_avoid_mask_value():
            return 0

    from tempo import Tempo
    from tempo.config import _ResolvedConfig
    from tempo.types import ReplanSettings, TrajectoryConstraints, FollowerGains

    config = _ResolvedConfig(
        ReplanSettings.defaults(),
        TrajectoryConstraints(5.0, 6.0, 7.0),
        FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        0.4,
    )
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: Pack()))
    # Committing a leg resolves Speed.FULL against the active config.
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    Setlist._reset_registry_for_testing()
    yield
    Setlist._reset_registry_for_testing()


def _route():
    # Leg options follow the leg they apply to.
    return Composer.start_at(_Pose(1, 2, 0.25)).to(_Point(3, 4)).run(0, 1, object())


def test_primary_direct_surface_freezes_and_creates_fresh_runtime(monkeypatch):
    composer = _route()
    first = composer._new_runtime_for_testing()
    second = composer._new_runtime_for_testing()
    assert first is not second
    assert composer.is_frozen()
    assert as_pose(first.start_pose) == as_pose(second.start_pose) == _Pose(1, 2, 0.25)
    assert first._segments_view()[0].target == _Point(3, 4)
    with pytest.raises(RuntimeError, match="frozen"):
        composer.to(_Point(5, 6))


def test_schedule_reuses_one_root():
    Setlist.configure(commands2.Subsystem(), lambda: None, lambda pose: None, lambda speeds: None)
    seen = []
    Setlist._set_scheduler_for_testing(seen.append)

    composer = Composer.start_at(_Pose(1, 2, 0.25)).to(_Point(3, 4))
    composer.schedule()
    composer.schedule()
    # one root, which compiles a fresh tree on every run and keeps what pre-planning warmed.
    assert len(seen) == 2 and seen[0] is seen[1]
    assert composer.is_frozen()


def test_missing_setlist_bindings_leave_composer_authorable_then_schedule_fresh():
    composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0))

    with pytest.raises(RuntimeError) as error:
        composer.schedule()
    assert str(error.value) == "[Tempo] Setlist.configure(...) must be called before use"
    assert not composer.is_frozen()

    composer.to(_Point(2, 0))
    scheduled = []
    Setlist.configure(
        commands2.Subsystem(),
        lambda: None,
        lambda pose: None,
        lambda speeds: None,
    )
    Setlist._set_scheduler_for_testing(scheduled.append)

    composer.schedule()

    assert composer.is_frozen()
    assert len(scheduled) == 1
    # a route schedules as a one-route auto, through the root its pre-planning warms.
    assert scheduled[0] is composer._direct_auto()._root_for_testing(False)
    first_runtime = composer._new_runtime_for_testing()
    second_runtime = composer._new_runtime_for_testing()
    assert first_runtime is not second_runtime
    assert first_runtime._segment_count == second_runtime._segment_count == 2


def test_failed_freeze_is_recoverable_and_does_not_freeze():
    composer = Composer.start_at(_Pose(0, 0, 0))
    with pytest.raises(ValueError, match="completed segment"):
        composer._new_runtime_for_testing()
    assert not composer.is_frozen()
    composer.to(_Point(1, 0))
    assert composer._new_runtime_for_testing()._segment_count == 1


def test_pending_direct_options_must_be_committed():
    # an option with no leg to bind to raises a named error at the call site,
    # ahead of any freeze.
    composer = Composer.start_at(_Pose(0, 0, 0))
    with pytest.raises(RuntimeError, match="leg options follow the leg"):
        composer.run_after(object())
    assert not composer.is_frozen()
    composer.to(_Point(1, 0)).run_after(object())
    assert len(composer._new_runtime_for_testing()._segments_view()[0].run_after) == 1


def test_unknown_final_heading_is_preserved_by_reactive_end():
    composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0)).aim_target(lambda: 0.5)
    segment = composer._new_runtime_for_testing()._segments_view()[0]
    assert segment.rotation.keyframes == []
    assert len(segment.aims) == 1


def test_a_holding_leg_after_a_reactive_aim_has_no_fixed_exit_heading():
    """the core starts the legs after a leg that a reactive aim alone steers at
    the heading the aim left, so a holding last leg that carry reaches has no
    fixed end. A keyframe, a leg facing travel or a leg on a differential base
    stops the carry. Mirrors Java ComposerDirectTest."""
    from tempo.composer import _static_exit_heading_rad
    from tempo.control_law import Control

    hub = _Point(9, 9)
    tank = Control._of_base(Control.Base.DIFFERENTIAL, 0.0, 0.6)

    def exit_of(composer):
        frozen = composer._freeze()
        # the freeze keeps the heading the core resolves from the frozen legs, which a
        # Setlist reads as it compiles each run
        resolved = _static_exit_heading_rad(frozen["segments"])
        assert frozen["static_exit_heading_rad"] == resolved
        return resolved

    def start():
        return Composer.start_at(_Pose(0, 0, 0.25))

    assert exit_of(start().to(_Point(2, 0)).aim_target(hub).to(_Point(3, 0))
                   .to(_Point(4, 0))) is None
    assert exit_of(start().to(_Point(2, 0)).aim_target(hub).to(_Pose(3, 0, 1.0))
                   .to(_Point(4, 0))) == 1.0
    assert exit_of(start().to(_Point(2, 0)).aim_target(hub).to(_Point(3, 0)).facing_travel()
                   .to(_Point(4, 0))) == 0.25
    assert exit_of(start().to(_Point(2, 0)).aim_target(hub).to(_Point(3, 0)).control(tank)
                   .to(_Point(4, 0)).control(Control.standard())) == 0.25
    assert exit_of(start().to(_Point(2, 0)).aim_target(hub).to(_Point(3, 0))
                   .control(tank)) == 0.25
    # a differential leg follows its path's heading and refuses an aim.
    with pytest.raises(RuntimeError, match="leg 1: a differential drivetrain"):
        exit_of(start().control(tank).to(_Point(2, 0)).aim_target(hub).to(_Point(3, 0))
                .control(Control.standard()))


def test_invalid_direct_rotation_does_not_publish_pending_draft():
    composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0))
    with pytest.raises(TypeError):
        composer.aim_target(object())
    assert composer._new_runtime_for_testing()._segment_count == 1


def test_falsey_alliance_source_is_preserved_and_remains_lazy():
    class FalseySupplier:
        def __init__(self):
            self.calls = 0

        def __bool__(self):
            return False

        def __call__(self):
            self.calls += 1
            return Alliance.BLUE

    supplier = FalseySupplier()
    Tempo._alliance_source_for_testing(supplier)
    composer = (
        Composer.start_at(_Pose(0, 0, 0))
        .origin_alliance(Alliance.BLUE)
        .to(_Point(1, 0))
    )

    runtime = composer._new_runtime_for_testing()
    assert supplier.calls == 0

    # resolving the flip state is the only seam that consults the source: a
    # route is built long before the driver station reports which alliance it
    # is playing.
    runtime._resolve_flip_state()
    assert supplier.calls == 1
    assert runtime.runtime_alliance is Alliance.BLUE
    assert not runtime.is_flipped
    assert as_pose(runtime.start_pose) == _Pose(0, 0, 0)
