"""a route whose drivetrain reports its motion steps its first command from
that motion within the first leg's limits, against
``tests/fixtures/api/measuredMotion.json``, the table Java and C++ replay too.
Mirrors the Java ``MeasuredMotionTest``."""

import json
import math
from pathlib import Path

import pytest

pytest.importorskip("wpimath")
from ._robotpy import DCMotor, call  # noqa: E402

from tempo import Composer, Tempo  # noqa: E402
from tempo._geometry import _Pose  # noqa: E402
from tempo.config import (  # noqa: E402
    ModuleConfigs, TempoConfig,
)
from tempo.game_pack import GamePack  # noqa: E402

from .conftest import _native_available  # noqa: E402

_ROOT = Path(__file__).parent.parent.parent
_INCH = 0.0254


@pytest.fixture
def table():
    if not _native_available():
        pytest.skip("libtempo_core not available")
    fixture = json.loads((_ROOT / "tests/fixtures/api/measuredMotion.json").read_text())
    module = (ModuleConfigs().wheel_radius(2 * _INCH).top_speed(4.81584).cof(2.0)
              .motor(call(DCMotor, "krakenX60FOC", 1)).ratio(6.03).stator_current_limit(100.0))
    config = (TempoConfig().with_module(module).with_mass(60.6226203)
              .with_module_offsets(*(tuple(xy) for xy in fixture["robot"]["moduleOffsets"]))
              .with_frame(27.5 * _INCH, 27.0 * _INCH))
    Tempo.use_game_pack_for_testing(GamePack.load(_ROOT / "assets/fields/rebuilt-2026.toml"))
    Tempo.configure(config)
    yield fixture
    Tempo.reset_for_testing()


def test_the_first_command_steps_from_the_measured_motion(table):
    for case in table["cases"]:
        x, y, heading = case["start"]
        route = (Composer.start_at(_Pose(x, y, heading)).limits(*case["limits"])
                 .to(*case["target"]))
        auto = route._new_runtime_for_testing()
        try:
            measured_x = measured_y = 0.0
            if case["measured"] is not None:
                vx, vy, omega = case["measured"]
                auto._set_measured_motion(vx, vy, omega)
                measured_x = vx * math.cos(heading) - vy * math.sin(heading)
                measured_y = vx * math.sin(heading) + vy * math.cos(heading)
            first = auto._tick(_Pose(x, y, heading), 0.0)
            field_x = first.vx_mps * math.cos(heading) - first.vy_mps * math.sin(heading)
            field_y = first.vx_mps * math.sin(heading) + first.vy_mps * math.cos(heading)
            step = math.hypot(field_x - measured_x, field_y - measured_y)
            assert step <= case["maxStep"], (case["name"], first, step)
        finally:
            auto.close()


@pytest.mark.parametrize("started", [False, True])
@pytest.mark.parametrize("clock", [math.nan, math.inf, -math.inf])
def test_a_non_finite_clock_discards_the_measured_reading(table, started, clock):
    route = Composer.start_at(_Pose(2, 2, 0)).limits(2, 1, 1).to(6, 2)
    auto = route._new_runtime_for_testing()
    try:
        pose = _Pose(2, 2, 0)
        if started:
            auto._tick(pose, 0.0)
        auto._set_measured_motion(1.5, 0, 0)
        auto._tick(pose, clock)
        resumed = auto._tick(pose, 0.02)
        # the discarded 1.5 m/s is not what the command steps from: it is
        # within one loop of the acceleration ceiling of rest
        from tempo._route_config import config_handle
        ceiling = config_handle(Tempo.config()).command_ceilings()[1]
        assert math.hypot(resumed.vx_mps, resumed.vy_mps) <= ceiling * 0.02 + 1e-9
    finally:
        auto.close()
