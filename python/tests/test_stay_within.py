"""tests for the Composer stay_within (keep-in) API and KeepIn (pure Python)."""

from __future__ import annotations
import pytest

from tempo.types import TempoException
from tempo._geometry import _Pose, _Point
from tempo.composer import Composer
from tempo.keep_in import KeepIn, Zone
from tempo.region import Region
from .conftest import requires_native


class _FakePack:
    _native_pack = None

    def handle(self):
        from tempo.game_pack import GamePack
        from .conftest import _MINIMAL_PACK_TOML
        if self._native_pack is None:
            self._native_pack = GamePack.from_toml(_MINIMAL_PACK_TOML)
        return self._native_pack.handle()

    def _default_avoid_mask_value(self):
        return 0

    def _avoid_zone_mask(self, _):
        return 0

    # a ready Tempo bounds-checks route coordinates against the pack.
    def field_length_m(self):
        return 20.0

    def field_width_m(self):
        return 20.0

    def is_rotationally_symmetric(self):
        return False

    def _element_bounds(self, id_str):
        # neutralZone bounds from the rebuilt-2026 pack.
        return (5.2, 0.0, 11.3, 8.069) if id_str == "neutralZone" else None


class _FakeTempo:
    _pack = _FakePack()

    @classmethod
    def is_ready(cls):
        return True

    @classmethod
    def pack(cls):
        return cls._pack

    @classmethod
    def config(cls):
        from .conftest import _make_test_config
        return _make_test_config()

    @classmethod
    def alliance_source(cls, source=None):
        from tempo.alliance import Alliance

        return Alliance.from_driver_station


def _make_composer(monkeypatch) -> Composer:
    import tempo.tempo_facade as facade
    monkeypatch.setattr(facade, "Tempo", _FakeTempo)
    return Composer()


# KeepIn value type

def test_keep_in_factories_and_grow():
    r = KeepIn.rectangle(0, 0, 4, 4)
    assert isinstance(r, KeepIn.Rectangle)
    grown = r.grown_by(0.5)
    assert grown.min_x_m == -0.5 and grown.max_x_m == 4.5
    c = KeepIn.circle(1, 2, 3)
    assert c.grown_by(0.5).radius_m == 3.5


def test_keep_in_validation():
    with pytest.raises(ValueError):
        KeepIn.rectangle(4, 0, 4, 4)  # min == max
    with pytest.raises(ValueError):
        KeepIn.circle(0, 0, 0)


# Composer API

def test_stay_within_custom_region(monkeypatch):
    _make_composer(monkeypatch)
    c = Composer.start_at(_Pose(6, 4, 0)).to(_Point(10, 4)) \
        .stay_within(Region.rectangle(5.2, 0.0, 11.3, 8.069))
    c._close_open_leg()
    keep_in = c._segments[0].keep_in
    assert len(keep_in) == 1
    assert isinstance(keep_in[0], KeepIn.Rectangle)


def test_stay_within_named_zone_resolves(monkeypatch):
    _make_composer(monkeypatch)
    c = Composer.start_at(_Pose(6, 4, 0)).to(_Point(10, 4)) \
        .stay_within(Zone.named("neutralZone"))
    c._close_open_leg()
    r = c._segments[0].keep_in[0]
    assert isinstance(r, KeepIn.Rectangle)
    assert r.min_x_m == pytest.approx(5.2)
    assert r.max_x_m == pytest.approx(11.3)


def test_stay_within_distance_of_grows(monkeypatch):
    _make_composer(monkeypatch)
    c = Composer.start_at(_Pose(6, 4, 0)).to(_Point(10, 4)) \
        .stay_within(Region.near(Zone.named("neutralZone"), 0.5))
    c._close_open_leg()
    r = c._segments[0].keep_in[0]
    assert r.min_x_m == pytest.approx(5.2 - 0.5)
    assert r.max_x_m == pytest.approx(11.3 + 0.5)


def test_stay_within_unknown_element_raises(monkeypatch):
    _make_composer(monkeypatch)
    route = Composer.start_at(_Pose(6, 4, 0)).to(_Point(10, 4))
    with pytest.raises(TempoException):
        route.stay_within(Zone.named("nope"))


def test_stay_within_is_per_segment(monkeypatch):
    _make_composer(monkeypatch)
    c = Composer.start_at(_Pose(6, 4, 0)).to(_Point(10, 4)) \
        .stay_within(Region.rectangle(5.2, 0.0, 11.3, 8.069))
    c.to(_Point(11, 4))
    c._close_open_leg()
    assert len(c._segments[0].keep_in) == 1
    assert len(c._segments[1].keep_in) == 0


def test_stay_within_rejects_bad_arg(monkeypatch):
    c = _make_composer(monkeypatch)
    with pytest.raises(TypeError):
        c.to(_Point(10, 4)).stay_within(object())


# Native (real pack + replanner)

@requires_native
def test_element_bounds_native(tempo_pack):
    b = tempo_pack._element_bounds("neutralZone")
    assert b is not None
    assert b[0] == pytest.approx(5.2)
    assert b[2] == pytest.approx(11.3)
    assert tempo_pack._element_bounds("doesNotExist") is None


@requires_native
def test_replanner_keep_in_keeps_poses_inside(tempo_pack):
    from tempo.replanner import Replanner
    from tempo._heading_spec import HeadingSpec
    from tempo.alliance import Alliance
    from tempo.config import _ResolvedConfig
    from tempo.types import ReplanSettings, TrajectoryConstraints, FollowerGains

    config = _ResolvedConfig(
        ReplanSettings.defaults(),
        TrajectoryConstraints(5, 6, 7, 0, 0),
        FollowerGains.defaults(),
        0.4,
    )
    region = [KeepIn.rectangle(5.2, 0.0, 11.3, 8.069)]  # neutralZone

    with Replanner.build(
        tempo_pack, config, Alliance.NEUTRAL, HeadingSpec.hold(0.0),
        _Pose(6.0, 4.0, 0.0), _Point(10.0, 4.0), 0.0,
        tempo_pack._default_avoid_mask_value(), [], region,
    ) as r:
        poses = r.planned_poses(20)
        assert len(poses) >= 2
        for p in poses:
            assert 5.2 - 1e-6 <= p.x <= 11.3 + 1e-6
            assert 0.0 - 1e-6 <= p.y <= 8.069 + 1e-6
