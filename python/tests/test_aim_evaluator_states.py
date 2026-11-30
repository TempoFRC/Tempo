"""the host :class:`~tempo.aim_evaluator.AimEvaluator` follows the core's
``AimState`` (rust/core/src/aim.rs): a state condition (``inside``, ``when``)
steers only while it holds and arms again as the most recent aim; an edge
condition (``entered``) holds to the end of the leg; a change of steering
slews at the incoming cap, else the outgoing cap, else the robot's limit, and
hands back to the planned heading the same way. Mirrors the core's aim tests
and the Java and C++ AimEvaluator tests."""

from __future__ import annotations

import math

import pytest

from .conftest import _MINIMAL_PACK_TOML, requires_native

# centered at (4, 4).
_CORNER = """
[[field.zones]]
id = "cornerZone"
type = "rectangle"
minM = [2.0, 2.0]
maxM = [6.0, 6.0]
"""

_NO_LIMIT = math.inf


@pytest.fixture
def corner_pack():
    from tempo.game_pack import GamePack
    with GamePack.from_toml(_MINIMAL_PACK_TOML + _CORNER) as pack:
        yield pack


def _evaluator(aims, pack=None, max_rate=_NO_LIMIT, planned=None):
    from tempo.aim_evaluator import AimEvaluator
    from tempo._geometry import _Point
    evaluator = AimEvaluator(aims, pack, _Point(0.0, 4.0), _Point(10.0, 4.0),
                             None, 0.0, max_rate)
    if planned is not None:
        evaluator._planned_from(lambda now_s: planned)
    return evaluator


def _pose(x=0.0, y=4.0):
    from tempo._geometry import _Pose
    return _Pose(x, y, 0.0)


def _heading(value):
    from tempo._aim import Aim
    return Aim.supplied(lambda: value)


def test_a_when_aim_steers_only_while_its_predicate_holds_and_rearms_as_the_latest():
    from tempo.condition import Condition
    holds = [False]
    aims = [_heading(1.0).from_(0.0),
            _heading(2.0).when(Condition.when(lambda: holds[0]))]
    evaluator = _evaluator(aims)
    assert evaluator.override_rad(_pose(), 0.00) == 1.0
    holds[0] = True
    assert evaluator.override_rad(_pose(), 0.02) == 2.0
    # the predicate stops holding: the aim releases and the earlier one steers.
    holds[0] = False
    assert evaluator.override_rad(_pose(), 0.04) == 1.0
    # and it arms again, as the most recent, when the predicate holds again.
    holds[0] = True
    assert evaluator.override_rad(_pose(), 0.06) == 2.0


@requires_native
def test_an_inside_aim_releases_on_leaving_and_an_entered_aim_holds(corner_pack):
    from tempo.condition import Condition
    inside = _evaluator([_heading(2.0).when(Condition.inside("cornerZone"))],
                        corner_pack, planned=0.0)
    entered = _evaluator([_heading(2.0).when(Condition.entered("cornerZone"))],
                         corner_pack, planned=0.0)
    assert math.isnan(inside.override_rad(_pose(1.0), 0.00))
    assert math.isnan(entered.override_rad(_pose(1.0), 0.00))
    assert inside.override_rad(_pose(4.0), 0.02) == 2.0
    assert entered.override_rad(_pose(4.0), 0.02) == 2.0
    # out of the zone: the state aim lets go (no limit, so straight back to
    # the plan); the edge aim holds to the end of the leg.
    assert math.isnan(inside.override_rad(_pose(7.0), 0.04))
    assert entered.override_rad(_pose(7.0), 0.04) == 2.0
    assert inside.override_rad(_pose(4.0), 0.06) == 2.0


def _handoff(caps, max_rate):
    """aim 0 (heading 0) armed first, then aim 1 (heading 1) at t = 0.1."""
    from tempo.condition import Condition
    second = [False]
    aims = [_heading(0.0).from_(0.0), _heading(1.0).when(Condition.when(lambda: second[0]))]
    aims = [aim.turning_at(cap) if cap is not None else aim for aim, cap in zip(aims, caps)]
    evaluator = _evaluator(aims, max_rate=max_rate)
    assert evaluator.override_rad(_pose(), 0.0) == 0.0
    second[0] = True
    return evaluator


def test_a_handoff_slews_at_the_incoming_cap():
    evaluator = _handoff([None, 1.0], 4.0)
    assert evaluator.override_rad(_pose(), 0.1) == pytest.approx(0.1)
    assert evaluator.override_rad(_pose(), 0.6) == pytest.approx(0.6)


def test_a_handoff_to_an_uncapped_aim_slews_at_the_outgoing_cap():
    evaluator = _handoff([0.5, None], 4.0)
    assert evaluator.override_rad(_pose(), 1.0) == pytest.approx(0.5)
    assert evaluator.override_rad(_pose(), 2.0) == pytest.approx(1.0)
    # reached: the uncapped aim follows its target from here on.
    assert evaluator.override_rad(_pose(), 2.02) == pytest.approx(1.0)


def test_a_handoff_between_uncapped_aims_slews_at_the_robot_limit():
    evaluator = _handoff([None, None], 2.0)
    assert evaluator.override_rad(_pose(), 0.25) == pytest.approx(0.5)
    assert evaluator.override_rad(_pose(), 0.50) == pytest.approx(1.0)


def test_with_no_limit_anywhere_a_handoff_is_immediate():
    evaluator = _handoff([None, None], _NO_LIMIT)
    assert evaluator.override_rad(_pose(), 0.02) == 1.0


def test_the_last_aim_slews_back_to_the_planned_heading_then_hands_over():
    from tempo.condition import Condition
    holds = [True]
    aim = _heading(1.0).when(Condition.when(lambda: holds[0])).turning_at(0.5)
    planned = [1.0]
    evaluator = _evaluator([aim], max_rate=4.0)
    evaluator._planned_from(lambda now_s: planned[0])
    assert evaluator.override_rad(_pose(), 0.0) == 1.0
    holds[0] = False
    planned[0] = 0.0
    assert evaluator.override_rad(_pose(), 1.0) == pytest.approx(0.5)
    assert math.isnan(evaluator.override_rad(_pose(), 2.0))


def test_an_uncapped_aim_slews_back_at_the_robot_limit():
    from tempo.condition import Condition
    holds = [True]
    planned = [1.0]
    evaluator = _evaluator([_heading(1.0).when(Condition.when(lambda: holds[0]))],
                           max_rate=2.0)
    evaluator._planned_from(lambda now_s: planned[0])
    assert evaluator.override_rad(_pose(), 0.0) == 1.0
    holds[0] = False
    planned[0] = 0.0
    assert evaluator.override_rad(_pose(), 0.25) == pytest.approx(0.5)
    assert math.isnan(evaluator.override_rad(_pose(), 0.5))


def test_a_supplied_value_of_the_wrong_type_names_what_came_back():
    from tempo.condition import Condition
    evaluator = _evaluator([_heading("north").when(Condition.always())])
    with pytest.raises(TypeError, match=r"\[Tempo\] an aim target's callable returned str 'north'"):
        evaluator.override_rad(_pose(), 0.0)


# entry slew and supplier dropout: the same numbers as the core's tests of
# the same names in rust/core/src/aim.rs.


def _live(values, cap=None):
    """one aim armed from the start of the leg whose callable returns the
    next of ``values`` each tick."""
    aim = _heading_from(values).from_(0.0)
    return aim.turning_at(cap) if cap is not None else aim


def _heading_from(values):
    from tempo._aim import Aim
    return Aim.supplied(lambda: values[0])


def _following(aims, max_rate, planned):
    evaluator = _evaluator(aims, max_rate=max_rate)
    evaluator._planned_from(lambda now_s: planned[0])
    return evaluator


def test_an_aim_that_starts_while_the_plan_steers_slews_from_the_planned_heading():
    # capped: from the planned 0 toward 1 at 0.5 rad/s.
    capped = _following([_live([1.0], cap=0.5)], 4.0, [0.0])
    assert capped.override_rad(_pose(), 0.0) == 0.0
    assert capped.override_rad(_pose(), 1.0) == pytest.approx(0.5)
    # uncapped: the robot's limit, then the target exactly once reached.
    value = [1.0]
    uncapped = _following([_live(value)], 2.0, [0.0])
    assert uncapped.override_rad(_pose(), 0.0) == 0.0
    assert uncapped.override_rad(_pose(), 0.25) == pytest.approx(0.5)
    assert uncapped.override_rad(_pose(), 1.0) == 1.0
    value[0] = 2.5
    assert uncapped.override_rad(_pose(), 1.02) == 2.5
    # no limit at all: the heading is taken at once.
    free = _following([_live([1.0])], _NO_LIMIT, [0.0])
    assert free.override_rad(_pose(), 0.0) == 1.0


def test_an_aim_that_arms_again_slews_from_the_planned_heading():
    from tempo.condition import Condition
    holds = [True]
    planned = [1.0]
    aim = _heading(1.0).when(Condition.when(lambda: holds[0]))
    evaluator = _following([aim], 2.0, planned)
    evaluator.override_rad(_pose(), 0.0)
    holds[0] = False
    planned[0] = 0.0
    assert math.isnan(evaluator.override_rad(_pose(), 1.0))
    holds[0] = True
    # one quarter second since the plan took over: 0.5 rad at 2 rad/s.
    assert evaluator.override_rad(_pose(), 1.25) == pytest.approx(0.5)


def test_a_live_aim_without_a_value_slews_back_to_the_plan_and_returns_from_it():
    value = [1.0]
    planned = [1.0]
    evaluator = _following([_live(value, cap=0.5)], 4.0, planned)
    evaluator.override_rad(_pose(), 0.0)
    value[0] = None
    planned[0] = 0.0
    assert evaluator.override_rad(_pose(), 1.0) == pytest.approx(0.5)
    assert math.isnan(evaluator.override_rad(_pose(), 2.0))
    # the value returns: from the planned heading at the cap again.
    value[0] = 1.0
    assert evaluator.override_rad(_pose(), 3.0) == pytest.approx(0.5)
    assert evaluator.override_rad(_pose(), 4.0) == 1.0


def test_an_entry_never_turns_faster_than_the_cap_or_the_limit():
    dt = 0.02
    for cap, limit in ((0.5, 4.0), (None, 2.0)):
        evaluator = _following([_live([3.0], cap=cap)], limit, [0.0])
        heading = evaluator.override_rad(_pose(), 0.0)
        assert heading == 0.0
        rate = cap if cap is not None else limit
        for tick in range(1, 20):
            following = evaluator.override_rad(_pose(), tick * dt)
            assert abs(following - heading) <= rate * dt + 1e-12
            heading = following


def test_a_when_predicate_is_read_once_per_tick():
    from tempo.condition import Condition
    calls = []

    def predicate():
        calls.append(None)
        return len(calls) % 3 != 0

    evaluator = _evaluator([_heading(1.0).when(Condition.when(predicate))])
    for tick in range(6):
        before = len(calls)
        evaluator.override_rad(_pose(), tick * 0.02)
        assert len(calls) == before + 1
