"""Tempo.configure() is the one-call init matching Java.

configure() plans on the game pack in the config, else the one a test installed
(``Tempo.use_game_pack_for_testing``), else ``deploy/tempo/game.toml``, else the
pack bundled with the Tempo package.
"""

from __future__ import annotations

from dataclasses import replace

import pytest

from tempo import GamePacks, Tempo, TempoException, _live_config, _pack_selection
from tempo.config import RobotFootprint
from tempo.game_pack import GamePack
from .conftest import _make_test_config, _MINIMAL_PACK_TOML, _TESTDATA_PACK, requires_native
from .test_config_parts import _swerve


@requires_native
def test_configure_without_install_loads_the_bundled_pack():
    Tempo.reset_for_testing()
    Tempo.configure(_make_test_config())
    assert Tempo.is_ready()
    assert Tempo.pack().field_length_m() > 0
    Tempo.reset_for_testing()


@requires_native
def test_bundled_game_pack_parses_fresh():
    Tempo.reset_for_testing()
    pack = Tempo.bundled_game_pack()
    assert pack.field_length_m() > 0
    pack.close()
    Tempo.reset_for_testing()


@requires_native
def test_configure_with_installed_code_pack():
    Tempo.reset_for_testing()
    Tempo.use_game_pack_for_testing(GamePack.load(_TESTDATA_PACK))
    Tempo.configure(_make_test_config())
    assert Tempo.is_ready()
    Tempo.reset_for_testing()


@requires_native
def test_installed_pack_persists_across_configure():
    """an installed code pack stays the active pack across reconfigures."""
    Tempo.reset_for_testing()
    installed = GamePack.load(_TESTDATA_PACK)
    Tempo.use_game_pack_for_testing(installed)
    Tempo.configure(_make_test_config())
    assert Tempo.pack() is installed
    Tempo.configure(_make_test_config())
    assert Tempo.pack() is installed, "the installed pack survives reconfigure"
    Tempo.reset_for_testing()


@requires_native
def test_configure_imports_what_the_first_update_runs(monkeypatch):
    """the first Tempo.update() runs on a robot loop, so configure() imports
    its modules beforehand and that loop reads no bytecode from disk."""
    from tempo import tempo_facade
    Tempo.reset_for_testing()
    monkeypatch.setattr(tempo_facade, "_update_modules", ())
    Tempo.configure(_make_test_config())
    assert [m.__name__ for m in tempo_facade._update_modules] == [
        "tempo._loop_priority", "tempo._auto_registry", "tempo._direct_runs"]
    Tempo.reset_for_testing()


_UNCONFIGURED = "[Tempo] no config is applied yet; call Tempo.configure(...) first"


def test_a_read_before_the_config_is_applied_names_the_call_that_applies_it():
    Tempo.reset_for_testing()
    for read in (Tempo.config, Tempo.pack):
        with pytest.raises(RuntimeError) as error:
            read()
        assert str(error.value) == _UNCONFIGURED


@requires_native
def test_a_route_authored_before_the_config_is_applied_names_the_call_that_applies_it():
    from tempo import Composer
    from tempo._geometry import _Point, _Pose
    Tempo.reset_for_testing()
    with pytest.raises(RuntimeError) as error:
        Composer.start_at(_Pose(1.0, 1.0, 0.0)).to(_Point(2.0, 1.0)).to(_Point(3.0, 1.0))
    assert str(error.value) == _UNCONFIGURED
    for author in (lambda: Tempo.composer(_Pose(1.0, 1.0, 0.0)),
                   lambda: Tempo.to(_Point(2.0, 1.0)),
                   lambda: Composer.named("Early").to(_Point(2.0, 1.0))):
        with pytest.raises(RuntimeError) as error:
            author()
        assert str(error.value) == _UNCONFIGURED


@requires_native
def test_the_same_config_applied_again_keeps_the_active_pack():
    """a config applied a second time loads the pack it loaded before, and the
    active pack stays, so the runtimes and plans built on it stay adoptable."""
    Tempo.reset_for_testing()
    Tempo.configure(_make_test_config())
    active = Tempo.pack()
    Tempo.configure(_make_test_config())
    assert Tempo.pack() is active
    # a pack object robot code holds, with the same content, is left open
    held = Tempo.bundled_game_pack()
    Tempo.configure(replace(_make_test_config(), selected_game_pack=held))
    assert Tempo.pack() is active
    assert held.field_length_m() > 0
    held.close()
    # another pack replaces it
    other = GamePack.load(_TESTDATA_PACK)
    Tempo.configure(replace(_make_test_config(), selected_game_pack=other))
    assert Tempo.pack() is other
    Tempo.reset_for_testing()


def _assembled(pack=None):
    config = _swerve().with_footprint(RobotFootprint.circle(0.4))
    return config if pack is None else config.with_game_pack(pack)


@pytest.fixture
def clean_tempo():
    Tempo.reset_for_testing()
    yield
    Tempo.reset_for_testing()


@requires_native
def test_a_shipped_pack_loads_when_its_config_is_installed(clean_tempo, monkeypatch):
    loads = []
    real = GamePack.bundled.__func__

    def counted(cls, pack):
        loads.append(pack)
        return real(cls, pack)

    monkeypatch.setattr(GamePack, "bundled", classmethod(counted))
    config = _assembled(GamePacks.REEFSCAPE_2025)
    assert loads == []
    Tempo.configure(config)
    assert loads == [GamePacks.REEFSCAPE_2025]
    active = Tempo.pack()
    assert active.field_length_m() == pytest.approx(17.548)
    Tempo.configure(config)
    assert Tempo.pack() is active, "a config applied again keeps the active pack"


@requires_native
def test_tempo_owns_a_loaded_pack_once_its_config_is_installed(clean_tempo):
    loaded = GamePack.from_toml(_MINIMAL_PACK_TOML)
    Tempo.configure(_assembled(loaded))
    assert Tempo.pack() is loaded
    Tempo.reset_for_testing()
    with pytest.raises(TempoException, match="closed"):
        loaded.field_width_m()


@requires_native
@pytest.mark.parametrize("shipped", [True, False], ids=["shipped", "loaded"])
def test_a_pack_in_the_config_wins_over_the_test_pack(clean_tempo, shipped):
    under = GamePack.from_toml(_MINIMAL_PACK_TOML)
    Tempo.use_game_pack_for_testing(under)
    part = GamePacks.REEFSCAPE_2025 if shipped else GamePack.load(_TESTDATA_PACK)
    Tempo.configure(_assembled(part))
    assert Tempo.pack() is not under
    if not shipped:
        assert Tempo.pack() is part
    assert under.field_width_m() == 20.0, "the test pack stays open under the config's"
    Tempo.configure(_assembled())
    assert Tempo.pack() is under


@requires_native
def test_no_pack_falls_through_to_deploy_and_then_the_bundled_pack(clean_tempo, tmp_path,
                                                                   monkeypatch):
    monkeypatch.setattr(_pack_selection, "deploy_directory", lambda: tmp_path)
    (tmp_path / "tempo").mkdir()
    deployed = tmp_path / "tempo" / "game.toml"
    deployed.write_text(_MINIMAL_PACK_TOML)
    Tempo.configure(_assembled())
    assert Tempo.pack().field_length_m() == 20.0

    deployed.unlink()
    Tempo.reset_for_testing()
    Tempo.configure(_assembled())
    with Tempo.bundled_game_pack() as bundled:
        assert Tempo.pack().field_length_m() == bundled.field_length_m()


@requires_native
def test_a_derived_config_applied_after_its_base_keeps_the_pack(clean_tempo):
    loaded = GamePack.from_toml(_MINIMAL_PACK_TOML)
    config = _assembled(loaded)
    Tempo.configure(config)
    Tempo.configure(config.with_tolerance(0.04, 0.05).with_obstacle_margin(0.2))
    assert Tempo.pack() is loaded
    assert loaded.field_length_m() == 20.0


@requires_native
def test_a_live_rebuild_keeps_the_pack(clean_tempo):
    loaded = GamePack.from_toml(_MINIMAL_PACK_TOML)
    margin = [0.10]
    config = _assembled(loaded).with_obstacle_margin(lambda: margin[0])
    Tempo.configure(config)
    installed = Tempo.config()
    margin[0] = 0.25
    assert _live_config.poll_now()
    assert Tempo.config() is not installed
    assert Tempo.config().obstacle_margin_m == pytest.approx(0.25)
    assert Tempo.config().selected_game_pack is loaded
    assert Tempo.pack() is loaded
    assert loaded.field_length_m() == 20.0


_CLOSED_PACK = "[Tempo] this game pack was closed when another pack replaced it; load it again"
_OTHER_PACK_TOML = _MINIMAL_PACK_TOML.replace("widthM = 20.0", "widthM = 21.0", 1)


def _refused_as_closed(*args, **kwargs):
    with pytest.raises(TempoException) as refusal:
        Tempo.configure(*args, **kwargs)
    assert str(refusal.value) == _CLOSED_PACK


@requires_native
def test_a_config_whose_pack_was_replaced_is_refused_and_changes_nothing(clean_tempo, monkeypatch):
    from tempo import _native

    first = GamePack.from_toml(_MINIMAL_PACK_TOML)
    second = GamePack.from_toml(_OTHER_PACK_TOML)
    first_config = _assembled(first)
    second_config = _assembled(second)
    check = lambda: True
    Tempo.configure(first_config)
    Tempo.configure(second_config, check)
    bakes = []
    forgets = []
    monkeypatch.setattr(Tempo, "_prebake_field",
                        staticmethod(lambda config, pack: bakes.append(pack)))
    monkeypatch.setattr(_native._lib, "tempo_measured_lag_forget_v1",
                        lambda: forgets.append(True))

    _refused_as_closed(first_config)
    _refused_as_closed(first_config, lambda: False)

    assert Tempo.config() is second_config._resolved()
    assert Tempo.pack() is second
    assert Tempo._alliance_check() is check
    assert bakes == [], "a refused config bakes nothing"
    assert forgets == [], "a refused config keeps the measured drivetrain lag"
    assert Tempo.pack().field_width_m() == 21.0


@requires_native
def test_a_refused_config_leaves_the_drivetrain_wired(clean_tempo):
    pytest.importorskip("commands2")
    from tempo.wpi.setlist import Setlist

    first = GamePack.from_toml(_MINIMAL_PACK_TOML)
    second = GamePack.from_toml(_OTHER_PACK_TOML)
    first_config = _assembled(first)
    second_config = _assembled(second)
    check = lambda: True
    previous_bindings = Setlist._bindings
    previous_speeds = Setlist._robot_relative_speeds
    try:
        Tempo.configure(first_config)
        Tempo.configure(lambda: None, lambda pose: None, lambda: None, lambda speeds: None,
                        second_config, check)
        wired = Setlist._bindings
        speeds = Setlist._robot_relative_speeds

        _refused_as_closed(lambda: None, lambda pose: None, lambda: None, lambda speeds: None,
                           first_config, lambda: False)

        assert Setlist._bindings is wired
        assert Setlist._robot_relative_speeds is speeds
        assert Tempo.config() is second_config._resolved()
        assert Tempo.pack() is second
        assert Tempo._alliance_check() is check
        assert Tempo.pack().field_width_m() == 21.0
    finally:
        Setlist._bindings = previous_bindings
        Setlist._robot_relative_speeds = previous_speeds


@requires_native
def test_a_pack_replaced_while_a_build_holds_it_is_refused(clean_tempo):
    from tempo import _build_inputs

    first = GamePack.from_toml(_MINIMAL_PACK_TOML)
    second = GamePack.from_toml(_OTHER_PACK_TOML)
    first_config = _assembled(first)
    Tempo.configure(first_config)
    build = _build_inputs.capture()
    Tempo.configure(_assembled(second))
    assert first.field_width_m() == 20.0, "the build keeps it open"

    _refused_as_closed(first_config)
    assert Tempo.pack() is second

    build.release()
    assert Tempo.pack() is second
    assert Tempo.pack().field_width_m() == 21.0
    with pytest.raises(TempoException, match="closed"):
        first.handle()


@requires_native
def test_a_loaded_pack_applied_twice_in_a_row_is_reused(clean_tempo):
    loaded = GamePack.from_toml(_MINIMAL_PACK_TOML)
    config = _assembled(loaded)
    Tempo.configure(config)
    Tempo.configure(config)
    assert Tempo.pack() is loaded
    assert Tempo.pack().field_width_m() == 20.0


@requires_native
def test_a_shipped_pack_config_loads_again_after_another_pack_replaced_it(clean_tempo):
    shipped = _assembled(GamePacks.REEFSCAPE_2025)
    Tempo.configure(shipped)
    Tempo.configure(_assembled(GamePack.from_toml(_MINIMAL_PACK_TOML)))
    Tempo.configure(shipped)
    assert Tempo.pack().field_length_m() == pytest.approx(17.548)


@requires_native
def test_the_pack_loaded_again_is_accepted(clean_tempo):
    first = GamePack.from_toml(_MINIMAL_PACK_TOML)
    first_config = _assembled(first)
    Tempo.configure(first_config)
    Tempo.configure(_assembled(GamePack.from_toml(_OTHER_PACK_TOML)))
    _refused_as_closed(first_config)

    again = GamePack.from_toml(_MINIMAL_PACK_TOML)
    Tempo.configure(_assembled(again))
    assert Tempo.pack() is again
    assert Tempo.pack().field_width_m() == 20.0
