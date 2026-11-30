import pytest

import tempo.tempo_facade as facade
from tempo.command_effect import CommandEffect
from tempo.composer import Composer
from tempo.robot_extension import RobotExtension
from tempo.tempo_facade import Tempo
from tempo.types import FollowerGains
from tempo._geometry import _Pose, _Point


def test_command_effect_factories():
    s = CommandEffect.set(RobotExtension.front(0.2))
    assert s.kind == CommandEffect.Kind.SET
    assert s.inline_extension == RobotExtension.front(0.2)
    assert s.extension_name is None

    w = CommandEffect.while_running("Front")
    assert w.kind == CommandEffect.Kind.WHILE_RUNNING
    assert w.extension_name == "Front"
    assert w.inline_extension is None

    assert CommandEffect.clear().kind == CommandEffect.Kind.CLEAR
    assert CommandEffect.none().kind == CommandEffect.Kind.NONE


def test_union_per_direction_max():
    f = RobotExtension.front(0.2)
    b = RobotExtension.back(0.3)
    assert f.union(b) == RobotExtension.rect(0.2, 0.3, 0.0, 0.0)


def test_union_with_none_is_identity():
    f = RobotExtension.front(0.2)
    assert f.union(RobotExtension.none()) == f
    assert RobotExtension.none().union(f) == f


def test_is_none_property():
    assert RobotExtension.none().is_none
    assert not RobotExtension.front(0.2).is_none


def _clear_registries():
    Tempo.extensions().clear()
    Tempo.commands().clear()


@pytest.fixture(autouse=True)
def _empty_registries():
    # the registries live on the Tempo singleton, so a test that leaves one
    # populated writes the next test's answers.
    _clear_registries()
    try:
        yield
    finally:
        _clear_registries()


def test_command_registry_resolves_named_inline_clear_dangling():
    Tempo.extensions().define("Front", RobotExtension.front(0.2))
    deploy, retract, dangling, unbound = object(), object(), object(), object()
    Tempo.commands() \
        .bind("deploy", deploy, CommandEffect.set("Front")) \
        .bind("retract", retract, CommandEffect.clear()) \
        .bind("dangling", dangling, CommandEffect.set("Missing"))

    d = Tempo.commands().effect_for(deploy)
    assert d.kind == CommandEffect.Kind.SET
    assert d.ext == RobotExtension.front(0.2)

    assert Tempo.commands().effect_for(retract).kind == CommandEffect.Kind.CLEAR
    assert Tempo.commands().effect_for(retract).ext == RobotExtension.none()
    assert Tempo.commands().effect_for(dangling).ext == RobotExtension.none()
    assert Tempo.commands().effect_for(unbound) is None
    assert Tempo.commands().get("deploy") is deploy

    assert Tempo.commands().effect_for(object()) is None  # never bound


def test_none_effect_is_dropped():
    plain = object()
    Tempo.commands().bind("plain", plain, CommandEffect.none())
    assert Tempo.commands().effect_for(plain) is None


# integration tests: build-time inference wired into Composer._new_runtime_for_testing()


class _FakePackForBuild:
    def _default_avoid_mask_value(self): return 0


class _FakeConfigForBuild:
    """the footprint and constraint config used by native-library-free
    command-effect authoring tests.

    also carries constraints, because an unstated leg speed is Speed.FULL, which
    is a fraction of the configured limits."""
    footprint = None
    gains = FollowerGains.defaults()
    robot_radius_m = 0.4

    def is_differential(self):
        return False

    def resolved_footprint(self):
        from tempo.config import RobotFootprint
        return RobotFootprint.circle(self.robot_radius_m)

    @property
    def constraints(self):
        from tempo.types import TrajectoryConstraints
        return TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0)


def _patch_pack(monkeypatch):
    fake = _FakePackForBuild()
    monkeypatch.setattr(facade.Tempo, "pack", classmethod(lambda cls: fake))
    fake_config = _FakeConfigForBuild()
    monkeypatch.setattr(facade.Tempo, "config", classmethod(lambda cls: fake_config))


def test_during_set_persists_then_clear_reverts(monkeypatch):
    _patch_pack(monkeypatch)
    F = RobotExtension.front(0.2)
    Tempo.extensions().define("Front", F)
    deploy, retract, run = object(), object(), object()
    Tempo.commands() \
        .bind("deploy", deploy, CommandEffect.set("Front")) \
        .bind("retract", retract, CommandEffect.clear()) \
        .bind("run", run, CommandEffect.while_running("Front"))

    composer = Composer.start_at(_Pose(1, 1, 0))
    composer.to(_Point(2, 1)).run(0, 1, deploy)
    composer.to(_Point(3, 1))
    composer.to(_Point(4, 1)).run_before(retract)
    composer.to(_Point(5, 1)).run(0, 1, run)
    composer.to(_Point(6, 1))
    auto = composer._new_runtime_for_testing()
    s = auto._segments_view()
    assert s[0].extension == F
    assert s[1].extension == F
    assert s[2].extension == RobotExtension.none()
    assert s[3].extension == F
    assert s[4].extension == RobotExtension.none()


def test_explicit_wins_and_no_effects_stays_none(monkeypatch):
    _patch_pack(monkeypatch)
    Tempo.extensions().define("Front", RobotExtension.front(0.2))
    deploy = object()
    Tempo.commands().bind("deploy", deploy, CommandEffect.set("Front"))
    composer = Composer.start_at(_Pose(1, 1, 0))
    composer.extension(RobotExtension.back(0.3))
    composer.to(_Point(2, 1)).run(0, 1, deploy)
    auto = composer._new_runtime_for_testing()
    assert auto._segments_view()[0].extension == RobotExtension.back(0.3)


# lazy name resolution: bind before define

def test_bind_before_define_resolves_to_the_later_extension():
    """a named effect bound before define() resolves to the extension defined later."""
    deploy = object()
    # bind first, before any define()
    Tempo.commands().bind("deploy", deploy, CommandEffect.set("Front"))
    # define after bind
    Tempo.extensions().define("Front", RobotExtension.front(0.2))
    r = Tempo.commands().effect_for(deploy)
    assert r is not None
    assert r.kind == CommandEffect.Kind.SET
    assert r.ext == RobotExtension.front(0.2)


# None-command safety

def test_none_command_bind_stores_nothing():
    """bind() with command=None must not store anything and must not raise."""
    Tempo.commands().bind("x", None, CommandEffect.set("Front"))
    assert Tempo.commands().effect_for(None) is None
    assert Tempo.commands().get("x") is None


def test_none_timed_trigger_command_is_harmless(monkeypatch):
    """a TimedTrigger with command=None in a segment must not raise during build/inference."""
    _patch_pack(monkeypatch)
    from tempo.composer import TimedTrigger
    composer = Composer.start_at(_Pose(1, 1, 0))
    composer.to(_Point(2, 1))
    # run rejects a null command, so plant one the way the loader would.
    composer._open_leg.timed_triggers.append(
        TimedTrigger(None, 0.5, TimedTrigger.TimingMode.PATH_PROGRESS, 1, False))
    auto = composer._new_runtime_for_testing()
    assert auto._segments_view()[0].extension == RobotExtension.none()


# transient while_running no-op and multiple set union

def test_run_before_after_whilerunning_stays_none(monkeypatch):
    """a segment whose only commands are run_before or run_after WHILE_RUNNING -> none()."""
    _patch_pack(monkeypatch)
    Tempo.extensions().define("Front", RobotExtension.front(0.2))
    before_cmd, after_cmd = object(), object()
    Tempo.commands() \
        .bind("before_cmd", before_cmd, CommandEffect.while_running("Front")) \
        .bind("after_cmd", after_cmd, CommandEffect.while_running("Front"))

    composer = Composer.start_at(_Pose(1, 1, 0))
    composer.to(_Point(2, 1)).run_before(before_cmd)
    composer.to(_Point(3, 1)).run_after(after_cmd)
    composer.to(_Point(4, 1))
    auto = composer._new_runtime_for_testing()
    s = auto._segments_view()
    assert s[0].extension == RobotExtension.none(), "before whileRunning should not affect footprint"
    assert s[1].extension == RobotExtension.none(), "after whileRunning should not affect footprint"
    assert s[2].extension == RobotExtension.none()


def test_multiple_set_during_union(monkeypatch):
    """two run_during SET commands on one segment produce a rect union of both extensions."""
    _patch_pack(monkeypatch)
    Tempo.extensions().define("Front", RobotExtension.front(0.2))
    Tempo.extensions().define("Back", RobotExtension.back(0.3))
    front_cmd, back_cmd = object(), object()
    Tempo.commands() \
        .bind("front_cmd", front_cmd, CommandEffect.set("Front")) \
        .bind("back_cmd", back_cmd, CommandEffect.set("Back"))

    composer = Composer.start_at(_Pose(1, 1, 0))
    composer.to(_Point(2, 1)) \
        .run(0, 1, front_cmd).run(0, 1, back_cmd)
    auto = composer._new_runtime_for_testing()
    expected = RobotExtension.rect(0.2, 0.3, 0.0, 0.0)
    assert auto._segments_view()[0].extension == expected
