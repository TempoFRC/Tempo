"""
shared test fixtures.

tests that require the native library are skipped if libtempo_core is not built.
tests that only exercise pure-Python logic (Composer, TempoAuto state machine)
run without any native dependency.

the robotpy-gated tests are the only coverage of the WPILib integration, so a run
without robotpy leaves that integration untested. See pytest_terminal_summary at
the bottom.
"""

from __future__ import annotations
import json
from pathlib import Path

import os
import pathlib
import pytest

# the tests tick routes faster than a robot loop, so every runtime they build
# makes each plan in the tick that needs it and repeats tick for tick; a robot
# runtime holds at rest for a plan made off its loop.
os.environ["TEMPO_PLANNING_MODE"] = "replay"

_REPO_ROOT = Path(__file__).parent.parent.parent
_TESTDATA_PACK = _REPO_ROOT / "tests" / "fixtures" / "planning" / "fields" / "rebuilt2026Legacy.toml"
#: the v2 pack, the one that declares [[terrain]] (bumpLeft / bumpRight).
_TERRAIN_PACK = _REPO_ROOT / "tests" / "fixtures" / "planning" / "fields" / "rebuilt2026Derived.toml"

_MINIMAL_PACK_TOML = """
[meta]
name = "Test"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"""


def config_refusal(name, **values):
    """the shared text of a config refusal from ``configParts.json``, with each
    call and setting in its Python spelling and ``values`` filling the rest."""
    table = json.loads((Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api"
                        / "configParts.json").read_text())
    text = table["messages"][name]
    for key, value in {**table["calls"]["python"], **values}.items():
        text = text.replace("{" + key + "}", value)
    return text


def _make_test_config():
    from tempo.config import _ResolvedConfig
    from tempo.types import ReplanSettings, TrajectoryConstraints, FollowerGains
    return _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0),
        gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        robot_radius_m=0.46,
    )


def _native_available() -> bool:
    try:
        from tempo._native import _lib  # noqa: F401
        return True
    except OSError:
        return False


requires_native = pytest.mark.skipif(
    not _native_available(),
    reason="libtempo_core not built; run: cd rust && cargo build --release",
)


def _resolved_segments(composer) -> list:
    """the legs of ``composer``'s route, as authored, as the core resolves them
    under the active config (``tempo_route_json_v1``); no game pack is needed."""
    import json
    from tempo import _route_config
    from tempo._route_serializer import authored
    from tempo.tempo_facade import Tempo
    composer._close_open_leg()
    handle = _route_config.read_route(authored(
        composer._start_pose, composer._origin_alliance, composer._segments,
        composer._speed_levels, 0, list(composer._custom_avoid_zones), 0,
        composer._start_bias))
    return json.loads(handle.text(_route_config.config_handle(Tempo.config()), None))["segments"]


@pytest.fixture(autouse=True)
def _reset_autos():
    """clear the auto registry around every test, so autos one test names
    never collide with the next test's."""
    from tempo import _auto_registry
    _auto_registry.reset_for_testing()
    yield
    _auto_registry.reset_for_testing()


def _flush_console() -> None:
    """print the lines Tempo's console thread still holds."""
    try:
        from tempo import _console
    except (ImportError, OSError):
        return
    _console.flush()


def _reading_after_the_console(capture):
    """``capture`` with a ``readouterr`` that first prints the lines Tempo's
    console thread still holds, so a test reads every line said before it
    looked, however long the thread has had."""
    read = capture.readouterr

    def readouterr():
        _flush_console()
        return read()

    capture.readouterr = readouterr
    return capture


@pytest.fixture
def capsys(capsys):
    return _reading_after_the_console(capsys)


@pytest.fixture
def capfd(capfd):
    return _reading_after_the_console(capfd)


@pytest.fixture(autouse=True)
def _console_lines_stay_in_their_test():
    """print the lines Tempo's console thread holds as a test starts and as it
    ends, so no test's line prints inside the next."""
    _flush_console()
    yield
    _flush_console()


def _setup_facade(config, pack):
    """set config and pack directly on the Tempo facade, bypassing configure()
    side effects (configure closes the currently active pack)."""
    import tempo.tempo_facade as _facade
    _facade.Tempo._active_config = config
    _facade.Tempo._active_pack = pack


# Function-scoped (not session): these install the pack on the shared Tempo
# singleton, and any test that calls Tempo.configure()/reset_for_testing() frees
# the currently-active pack's native handle. A session-scoped pack would then be
# used-after-close by a later test (order-dependent flake), so each test gets its
# own pack. Native load is sub-millisecond, so the isolation is cheap.
@pytest.fixture
def minimal_pack():
    """a minimal GamePack loaded from the inline TOML (no obstacles, 20 x 20 m)."""
    if not _native_available():
        pytest.skip("libtempo_core not available")
    from tempo.game_pack import GamePack
    from tempo.tempo_facade import Tempo

    config = _make_test_config()
    pack = GamePack.from_toml(_MINIMAL_PACK_TOML)
    _setup_facade(config, pack)
    yield pack
    # only close if not already closed by another fixture's reset
    if pack._handle:
        pack.close()
    Tempo.reset_for_testing()


@pytest.fixture
def terrain_pack():
    """the v2 test pack, the only one that declares crossable [[terrain]].

    needed by anything that calls ``.cross(...)``: the id resolves against the
    loaded pack while the route is being authored, so a pack without terrain
    cannot author a crossing at all.
    """
    if not _native_available():
        pytest.skip("libtempo_core not available")
    if not _TERRAIN_PACK.exists():
        pytest.skip(f"field fixture not found: {_TERRAIN_PACK}")
    from tempo.game_pack import GamePack
    from tempo.tempo_facade import Tempo

    config = _make_test_config()
    pack = GamePack.load(_TERRAIN_PACK)
    _setup_facade(config, pack)
    yield pack
    if pack._handle:
        pack.close()
    Tempo.reset_for_testing()


@pytest.fixture
def tempo_pack():
    """the archived REBUILT pack used by cross-language sequencing tests."""
    if not _native_available():
        pytest.skip("libtempo_core not available")
    if not _TESTDATA_PACK.exists():
        pytest.skip(f"field fixture not found: {_TESTDATA_PACK}")
    from tempo.game_pack import GamePack
    from tempo.tempo_facade import Tempo

    config = _make_test_config()
    pack = GamePack.load(_TESTDATA_PACK)
    _setup_facade(config, pack)
    yield pack
    if pack._handle:
        pack.close()
    Tempo.reset_for_testing()


def pytest_terminal_summary(terminalreporter, exitstatus, config) -> None:
    """Report that a run without robotpy leaves the WPILib adapter untested.

    every test behind ``importorskip("commands2")`` covers the WPILib adapter,
    the layer a robot runs. A "N passed, M skipped" line does not distinguish
    that gap from an ordinary skip, so the summary names the gap and the command
    that closes it.
    """
    import importlib.util

    if importlib.util.find_spec("commands2") is not None:
        return

    skipped = 0
    for report in terminalreporter.stats.get("skipped", []):
        longrepr = getattr(report, "longrepr", None)
        # (path, lineno, "Skipped: <reason>") for a module- or mark-level skip.
        reason = longrepr[2] if isinstance(longrepr, tuple) and len(longrepr) == 3 else ""
        if any(name in reason for name in ("commands2", "robotpy", "wpimath")):
            skipped += 1

    terminalreporter.write_sep("=", "WPILib integration NOT covered by this run", red=True)
    terminalreporter.write_line(
        f"robotpy is absent, so {skipped} skip entries here are WPILib coverage.")
    # a module-level importorskip reports as one skip whatever it holds, so the
    # entry count understates the gap.
    terminalreporter.write_line(
        "Whole modules skip as a single entry, so that undercounts the real tests.")
    terminalreporter.write_line(
        "This run does NOT gate tempo/wpi. Run the suite again on an interpreter")
    terminalreporter.write_line(
        "that has robotpy, or use python/run-suites.sh, which runs both.")


@pytest.fixture(autouse=True)
def _no_logging_between_tests():
    """every test starts and ends with nothing logged."""
    import sys
    from tempo.logging import TempoLogging
    yield
    TempoLogging.off()
    route_log = sys.modules.get("tempo.wpi._route_log")
    if route_log is not None:
        route_log._reset_for_testing()
