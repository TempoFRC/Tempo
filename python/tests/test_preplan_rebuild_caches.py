"""what a rebuilt pre-plan reuses. A Setlist route that flows into the next
reuses the flow request it made while the active config holds the values it
was made under and the active game pack is the one it was made under, holding
the pack weakly and no runtime; anything else, a list or dict the config holds
changed in place included, makes the request again. A warm-up's pre-plan report reuses the plan
counts that same warm-up read, and no read outside it ever does."""

from __future__ import annotations

import dataclasses
import gc
import json

import pytest

# the robotpy stack is optional; CI installs pytest only.
pytest.importorskip("commands2")

from tempo import Alliance, Arrival, Composer, GamePack, Setlist, Tempo, TempoLogging
from tempo._geometry import _Point, _Pose
from tempo._native_auto import NativeAutoRuntime
from tempo.tempo_auto import TempoAuto
from tempo.wpi import _warm_selection
from tempo.wpi.setlist import _root_routes_for_testing

from .conftest import _MINIMAL_PACK_TOML
from ._setlist_harness import harness  # noqa: F401  (fixture)


def _first():
    return (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
            .reset_odometry(True).to(_Point(5.0, 2.0)))


def _second(end_y=2.8):
    return (Composer.start_at(_Pose(5, 2, 0)).origin_alliance(Alliance.BLUE)
            .to(_Point(8.0, end_y)))


def _request(name, second=None):
    """the flow request supplier of the first route of a two-route Setlist,
    as its compiled tree hands it to each runtime it builds."""
    root = Setlist.named(name).drive(_first()).drive(second or _second()).command()
    root.warmup()
    route = _root_routes_for_testing(root)[0]
    supplier = route._runtime_factory()._flow_request
    assert supplier is not None, "the first route flows into the second"
    return supplier


@pytest.fixture
def serializations(monkeypatch):
    """counts the next routes resolved for a request on the calling thread."""
    counted = []
    real = TempoAuto._flow_target

    def counting(self):
        counted.append(self)
        return real(self)

    monkeypatch.setattr(TempoAuto, "_flow_target", counting)
    return counted


def _next(request):
    """the serialized route the request names the next route by
    (``tempo_route_json_v1``)."""
    return json.loads(request.route.text(request.config, Tempo.pack()))


def _content(request):
    """what a request asks of the core, its handles read as the route they
    resolve to."""
    return (request.fraction, request.free_heading, request.compare_heading,
            request.tolerance, _next(request))


def _kept(supplier):
    """the list the supplier keeps its request in."""
    cells = [cell.cell_contents for cell in supplier.__closure__
             if isinstance(cell.cell_contents, list)]
    assert len(cells) == 1
    return cells[0]


def _memo(supplier):
    """what the supplier keeps between calls."""
    return _kept(supplier)[0]


def test_a_rebuild_under_the_same_config_and_pack_reuses_the_request(harness, serializations):
    supplier = _request("same")
    made = supplier()
    count = len(serializations)
    assert supplier() is made
    assert len(serializations) == count, "a rebuild serializes nothing again"


def test_a_new_config_makes_the_request_again(harness, monkeypatch):
    supplier = _request("config")
    made = supplier()
    looser = dataclasses.replace(Tempo.config(), default_translation_tolerance_m=0.4)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: looser))
    again = supplier()
    assert again is not made
    assert again.tolerance[0] == pytest.approx(0.4)
    assert _content(again) == _content(_request("config, fresh")())


def test_an_equal_config_object_gets_the_same_request(harness, monkeypatch):
    supplier = _request("equal")
    made = supplier()
    equal = dataclasses.replace(Tempo.config())
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: equal))
    assert supplier() == made


def test_module_offsets_changed_in_place_make_the_request_again(harness, monkeypatch):
    offsets = ([0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3])
    config = dataclasses.replace(Tempo.config(), module_offsets_m=offsets)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    supplier = _request("offsets")
    near = _next(supplier())["config"]["maxAngularVelocityRadS"]
    for offset in offsets:
        offset[0] *= 2.0
        offset[1] *= 2.0
    far = _next(supplier())["config"]["maxAngularVelocityRadS"]
    assert far == pytest.approx(near / 2.0)


def test_terrain_caps_changed_in_place_make_the_request_again(harness, monkeypatch,
                                                                 serializations):
    from tempo import TerrainConfigs
    terrain = TerrainConfigs().cap("bumpLeft", 2.0)
    config = dataclasses.replace(Tempo.config(), terrain=terrain)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    supplier = _request("terrain")
    made = supplier()
    count = len(serializations)
    assert supplier() is made, "nothing changed"
    assert len(serializations) == count
    terrain.per_id_caps["bumpLeft"] = 0.5
    supplier()
    assert len(serializations) == count + 1, "a changed cap serializes the next route again"


def test_a_cap_changed_while_the_request_is_made_is_not_kept_under_the_new_value(
        harness, monkeypatch):
    """a cap robot code changes on another thread while the request is
    serialized (a warm-up making it in the background) leaves a request made
    from the old cap; it is not kept as the request for the new one."""
    from tempo import TerrainConfigs
    terrain = TerrainConfigs().cap("bumpLeft", 2.0)
    config = dataclasses.replace(Tempo.config(), terrain=terrain)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    supplier = _request("raced")
    _kept(supplier)[0] = None
    real = TempoAuto._flow_target
    changed = []

    def serialize_then_change(self):
        target = real(self)
        if not changed:
            changed.append(True)
            terrain.per_id_caps["bumpLeft"] = 0.5
        return target

    monkeypatch.setattr(TempoAuto, "_flow_target", serialize_then_change)
    raced = supplier()
    monkeypatch.setattr(TempoAuto, "_flow_target", real)
    again = supplier()
    assert again is not raced, "the request made under the old cap is made again"
    fresh_terrain = TerrainConfigs().cap("bumpLeft", 0.5)
    fresh = dataclasses.replace(Tempo.config(), terrain=fresh_terrain)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: fresh))
    assert _content(again) == _content(_request("raced, fresh")())


def test_a_new_pack_makes_the_request_again(harness, monkeypatch):
    supplier = _request("pack")
    made = supplier()
    with GamePack.from_toml(_MINIMAL_PACK_TOML) as other:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: other))
        again = supplier()
        assert again is not made
        assert _content(again) == _content(made)


def test_an_alliance_flip_reuses_the_request_the_core_flips(harness, monkeypatch):
    """the request names the next route in its authored frame; the core flips
    it for the runtime's alliance, so a flipped rebuild asks the same."""
    supplier = _request("alliance")
    made = supplier()
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.RED)
    assert supplier() is made
    assert _content(made) == _content(_request("alliance, red")())


def test_another_next_route_has_its_own_request(harness):
    lower = _request("lower")
    upper = _request("upper", _second(end_y=4.0))
    assert _next(lower()) != _next(upper())
    assert _next(upper())["segments"][0]["target"][1] == pytest.approx(4.0)


def test_a_recompiled_auto_keeps_its_own_request(harness):
    """each compiled tree links its steps afresh: nothing one tree kept
    reaches the next."""
    setlist = Setlist.named("recompiled").drive(_first()).drive(_second())
    first_tree = setlist.command()
    first_tree.warmup()
    first = _root_routes_for_testing(first_tree)[0]._runtime_factory()._flow_request
    second_tree = setlist.command()
    second_tree.warmup()
    second = _root_routes_for_testing(second_tree)[0]._runtime_factory()._flow_request
    assert first is not second
    assert _kept(first) is not _kept(second)
    assert _content(first()) == _content(second())


def test_the_kept_request_holds_no_runtime_and_lets_a_replaced_pack_go(harness, monkeypatch):
    supplier = _request("weak")
    supplier()
    _, pack_ref, request = _memo(supplier)
    assert request.route is not None
    assert pack_ref() is Tempo.pack()
    harness_pack = Tempo.pack()
    other = GamePack.from_toml(_MINIMAL_PACK_TOML)
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: other))
    supplier()
    kept = _memo(supplier)[1]
    assert kept() is other
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: harness_pack))
    other.close()
    del other
    gc.collect()
    assert kept() is None, "a replaced pack is not kept alive"
    assert not any(isinstance(o, (TempoAuto, NativeAutoRuntime))
                   for o in gc.get_referents(_memo(supplier)))


def _three_legs():
    return (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
            .reset_odometry(True).arrival(Arrival.STOP)
            .to(_Point(6.0, 2.0)).to(_Point(6.0, 6.0)).to(_Point(2.0, 6.0)))


def _command(harness, route):
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    return TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        route._new_runtime_for_testing, "authored", _clock=lambda: harness.t,
        _scheduler=harness.scheduler)


@pytest.fixture
def core_reads(monkeypatch):
    """counts the warm-progress reads that reach the core."""
    _warm_selection._reset_for_testing()
    counted = []
    real = NativeAutoRuntime.warm_progress

    def counting(self):
        counted.append(self)
        return real(self)

    monkeypatch.setattr(NativeAutoRuntime, "warm_progress", counting)
    return counted


def _warmed(harness):
    command = _command(harness, _three_legs())
    command.warmup()
    command._settle_warmup_for_testing()
    command.warmup()
    assert command.warm_progress().ready
    return command


def test_a_warm_up_reports_from_its_one_read(harness, core_reads):
    heard = []
    TempoLogging.pre_plan(heard.append).apply()
    command = _warmed(harness)
    core_reads.clear()
    command.warmup()
    assert len(core_reads) == 1, "the report reuses the warm-up's read"
    assert command._warm_counts is None, "nothing is kept past the warm-up"


def test_a_read_after_the_warm_up_asks_the_core(harness, core_reads):
    """no pre-plan consumer reads the counts this warm-up took: they end with
    it, and the next read, a loop later, asks the core."""
    command = _warmed(harness)
    command.warmup()
    assert command._warm_counts is None
    core_reads.clear()
    command.warm_progress()
    assert len(core_reads) == 1


def test_the_counts_a_warm_up_read_are_taken_once(harness, core_reads):
    command = _warmed(harness)
    command._warmup_here()
    assert command._warm_counts is not None
    core_reads.clear()
    command.warm_progress()
    assert core_reads == [], "the first read takes the warm-up's counts"
    command.warm_progress()
    assert len(core_reads) == 1, "a second read asks the core"


def test_a_setlist_warm_up_leaves_no_route_counts_behind(harness, core_reads):
    root = Setlist.named("Two").drive(_three_legs()).drive(
        Composer.start_at(_Pose(2, 6, 0)).origin_alliance(Alliance.BLUE)
        .arrival(Arrival.STOP).to(_Point(2.0, 9.0)).to(_Point(6.0, 9.0))).command()
    root.warmup()
    for route in _root_routes_for_testing(root):
        route._settle_warmup_for_testing()
    root.warmup()
    root.warmup()
    assert all(route._warm_counts is None for route in _root_routes_for_testing(root))
    core_reads.clear()
    root.warm_progress()
    assert len(core_reads) == len(_root_routes_for_testing(root))
