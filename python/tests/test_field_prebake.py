"""the field prebake ``Tempo.configure`` runs: the pack's plan graph for the
configured robot, baked on both alliances with the outline and avoid mask a
route sends, so the first auto's runtime and first plan find the field
indexed. A bake that fails says so and leaves configure working. Mirrors the
C++ ``FieldPrebakeTest`` and the Java ``TempoPrebakeTest``."""

import pytest

from .conftest import requires_native

# one avoid region, enabled by default, so the default avoid mask is not zero.
_AVOID_PACK = """
[meta]
name = "Prebake"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [8.0, 4.0]

[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [3.0, 3.0]
maxM = [4.0, 5.0]

[[regions]]
id = "allianceZone"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 8.0]
effect = "avoid"
"""


def _robot(radius_m=0.622, footprint=None):
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    return _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(4.8, 7.0, 8.1, 0.0, 0.0),
        gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        robot_radius_m=radius_m,
        footprint=footprint,
    )


def _square_robot():
    from tempo.config import RobotFootprint
    return _robot(footprint=RobotFootprint.square(0.88))


@pytest.fixture
def tempo():
    from tempo.tempo_facade import Tempo
    Tempo.reset_for_testing()
    yield Tempo
    Tempo.reset_for_testing()


@pytest.fixture
def bakes(monkeypatch):
    """record every bake configure asks for; ``status[0]`` is the answer."""
    from tempo import _native
    recorded = []
    status = [0]

    def recording(pack, alliance, radius, xy, count, plain, mask):
        recorded.append({
            "pack": pack, "alliance": alliance, "radius": radius,
            "xy": [xy[i] for i in range(2 * count)], "plain": plain, "mask": mask,
        })
        return status[0]

    monkeypatch.setattr(_native._lib, "tempo_auto_prebake_field", recording)
    return recorded


def _drive_plain_route(loops):
    """the commands of a route's first ``loops`` ticks from its start, on the active pack."""
    from tempo import Composer
    from tempo._geometry import _Point, _Pose
    from tempo._wpilib_version import poses_from_field_center
    start, end = _Pose(3.0, 2.0, 0.0), _Point(6.5, 2.4)
    if poses_from_field_center():
        # the bundled pack measures from the field center: a clear drive toward +X there.
        start, end = _Pose(-6.5, -2.4, 0.0), _Point(-3.0, -2.0)
    route = Composer.start_at(start).to(end)
    runtime = route._new_runtime_for_testing()
    try:
        start = runtime._runtime_start_pose()
        return [runtime.tick(start, 0.02 * i) for i in range(loops)]
    finally:
        runtime.close()


@requires_native
def test_configure_bakes_both_alliances_with_the_outline_and_mask_a_route_sends(tempo, bakes):
    from tempo import GamePack
    config = _square_robot()
    tempo.use_game_pack_for_testing(GamePack.from_toml(_AVOID_PACK))
    tempo.configure(config)
    assert len(bakes) == 2
    mask = tempo.pack()._default_avoid_mask_value()
    assert mask != 0
    outline = [c for v in config.resolved_footprint().vertices for c in (v.x, v.y)]
    for index, bake in enumerate(bakes):
        assert bake["alliance"] == index, "blue first, then red"
        assert bake["pack"] == tempo.pack().handle()
        assert bake["radius"] == 0.622
        assert bake["xy"] == outline
        assert bake["plain"] == 0
        assert bake["mask"] == mask


@requires_native
def test_configure_bakes_the_pack_in_the_config(tempo, bakes):
    from tempo import GamePack
    from .test_config_parts import _swerve
    loaded = GamePack.from_toml(_AVOID_PACK)
    tempo.configure(_swerve().with_footprint(_square_robot().footprint).with_game_pack(loaded))
    assert tempo.pack() is loaded
    assert [bake["alliance"] for bake in bakes] == [0, 1]
    assert all(bake["pack"] == loaded.handle() for bake in bakes)
    assert all(bake["mask"] == loaded._default_avoid_mask_value() != 0 for bake in bakes)


_WORKERS_PROBE = r'''
import os
import time

from tempo.config import RobotFootprint, _ResolvedConfig
from tempo.tempo_facade import Tempo
from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
from tempo._native import _lib

Tempo.configure(_ResolvedConfig(
    replan_settings=ReplanSettings.defaults(),
    constraints=TrajectoryConstraints(4.8, 7.0, 8.1, 0.0, 0.0),
    gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
    robot_radius_m=0.622,
    footprint=RobotFootprint.square(0.88),
))
own = os.getpriority(os.PRIO_PROCESS, 0)
# a worker reports its nice once it has started
deadline = time.monotonic() + 10.0
while (nice := _lib.tempo_pool_urgent_nice_v1()) == -2**31:
    assert time.monotonic() < deadline, "the urgent worker starts"
    time.sleep(0.001)
print("nice", own, nice)
'''


@requires_native
def test_configure_starts_the_planning_workers_from_its_thread(tempo, bakes):
    """on Linux the urgent worker runs at nice 0, or at this thread's nice
    where that is higher, since a worker cannot lower the nice it starts
    with; elsewhere the core reads no nice value. The probe runs in a fresh
    interpreter: the core starts its workers once per process, from whichever
    thread asks first, so a test that ran earlier in this one could already
    have started them."""
    import os
    import subprocess
    import sys
    from tempo._native import _lib
    if not sys.platform.startswith("linux"):
        tempo.configure(_square_robot())
        assert _lib.tempo_pool_urgent_nice_v1() == -2**31
        return
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path))
    probe = subprocess.run([sys.executable, "-c", _WORKERS_PROBE], env=env,
                           capture_output=True, text=True, timeout=60)
    assert probe.returncode == 0, probe.stdout + probe.stderr
    line = next(text for text in probe.stdout.splitlines() if text.startswith("nice "))
    own, nice = (int(value) for value in line.split()[1:])
    assert nice == max(own, 0), f"started from a thread at nice {own}"


@requires_native
def test_a_radius_only_config_bakes_the_circle_a_route_sends(tempo, bakes):
    tempo.configure(_robot(radius_m=0.5))
    assert len(bakes) == 2
    for bake in bakes:
        assert len(bake["xy"]) == 64
        assert bake["plain"] == 1
        assert bake["radius"] == 0.5


@requires_native
def test_the_core_bake_succeeds_without_a_console_line(tempo, capsys):
    from tempo import GamePack
    tempo.configure(_square_robot())
    tempo.use_game_pack_for_testing(GamePack.from_toml(_AVOID_PACK))
    tempo.configure(_square_robot())
    assert "prebake" not in capsys.readouterr().err


@requires_native
def test_a_refused_bake_says_why_and_leaves_configure_working(tempo, monkeypatch, capsys):
    from tempo import _native
    real = _native._lib.tempo_auto_prebake_field
    calls = []

    def refused(pack, alliance, radius, xy, count, plain, mask):
        calls.append(alliance)
        # the core's own refusal, reason and all.
        return real(None, alliance, radius, xy, count, plain, mask)

    monkeypatch.setattr(_native._lib, "tempo_auto_prebake_field", refused)
    tempo.configure(_square_robot())
    assert capsys.readouterr().err == "[Tempo] field prebake skipped: pack is null\n"
    assert calls == [0]
    assert tempo.is_ready()
    assert _drive_plain_route(5)[-1].vx > 0.0, "the route did not drive after a refused bake"


@requires_native
def test_a_throwing_bake_says_why_and_leaves_configure_working(tempo, monkeypatch, capsys):
    from tempo import _native

    def throwing(*_):
        raise MemoryError("the bake ran out of memory")

    monkeypatch.setattr(_native._lib, "tempo_auto_prebake_field", throwing)
    tempo.configure(_square_robot())
    assert capsys.readouterr().err == "[Tempo] field prebake skipped: the bake ran out of memory\n"
    assert tempo.is_ready()
    assert _drive_plain_route(5)[-1].vx > 0.0


@requires_native
def test_a_baked_pack_plans_exactly_as_an_unbaked_one(tempo, monkeypatch):
    from tempo import _native
    real = _native._lib.tempo_auto_prebake_field
    monkeypatch.setattr(_native._lib, "tempo_auto_prebake_field", lambda *_: 0)
    tempo.use_game_pack_for_testing(tempo.bundled_game_pack())
    tempo.configure(_square_robot())
    unbaked = _drive_plain_route(50)

    monkeypatch.setattr(_native._lib, "tempo_auto_prebake_field", real)
    tempo.use_game_pack_for_testing(tempo.bundled_game_pack())
    tempo.configure(_square_robot())
    baked = _drive_plain_route(50)

    assert unbaked[-1].vx > 0.0
    assert [(s.vx, s.vy, s.omega) for s in baked] == \
        [(s.vx, s.vy, s.omega) for s in unbaked]
