"""``Condition.near`` and the and, or and not combinations reach the core as the
trees of ``conditions`` in ``tests/fixtures/api/commandWorkflow.json``, which the
core's own test replays to decide each case. Mirrors the Java
``ConditionStateTest``."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from tempo import Condition

_TABLE = json.loads((Path(__file__).parents[2] / "tests" / "fixtures" / "api"
                     / "commandWorkflow.json").read_text())


def _build(tree: dict, predicates: dict, checks=None) -> Condition:
    """the condition a case's tree writes, its when leaves answering from
    ``predicates``; one name is one check object, read wherever the tree names
    it."""
    checks = {} if checks is None else checks
    if "near" in tree:
        return Condition.near(tuple(tree["near"]), tree["distanceM"])
    if "inside" in tree:
        return Condition.inside(tree["inside"])
    if "matchTime" in tree:
        return Condition.match_time(tree["matchTime"])
    if "when" in tree:
        name = tree["when"]
        if name not in checks:
            checks[name] = lambda: predicates[name]
        return Condition.when(checks[name])
    if "not" in tree:
        return ~_build(tree["not"], predicates, checks)
    op = "and" if "and" in tree else "or"
    parts = [_build(part, predicates, checks) for part in tree[op]]
    combined = parts[0]
    for part in parts[1:]:
        combined = combined & part if op == "and" else combined | part
    return combined


def _slotted(tree, names: list):
    """the table's tree with its named when leaves numbered in the order they
    first appear."""
    if isinstance(tree, dict):
        if "when" in tree:
            if tree["when"] not in names:
                names.append(tree["when"])
            return {"when": names.index(tree["when"])}
        return {key: _slotted(value, names) for key, value in tree.items()}
    if isinstance(tree, list):
        return [_slotted(item, names) for item in tree]
    return tree


@pytest.mark.parametrize("case", _TABLE["conditions"]["cases"], ids=lambda c: c["name"])
def test_the_shared_cases_go_to_the_core_as_written(case):
    condition = _build(case["condition"], case["predicates"])
    slots: list = []
    tree = condition.tree(slots)
    names: list = []
    assert tree == _slotted(case["condition"], names)
    assert len(slots) == len(names)
    for slot, name in enumerate(names):
        assert slots[slot]() is case["predicates"][name]


def test_the_named_combinators_match_the_operators():
    near = Condition.near((1.0, 1.0), 1.0)
    inside = Condition.inside("allianceZone")
    for named, operator in ((near.and_(inside), near & inside),
                            (near.or_(inside), near | inside), (near.not_(), ~near)):
        assert named.kind is operator.kind


def test_a_combination_goes_to_the_core_as_a_tree():
    near = Condition.near((1.0, 1.0), 1.0)
    assert near.wire_kind == "TREE"
    assert near.and_(Condition.inside("z")).wire_kind == "TREE"
    assert Condition.inside("z").wire_kind == "INSIDE"


def test_a_callable_combines_as_a_when():
    slots: list = []
    tree = Condition.near((0.0, 0.0), 1.0).and_(lambda: False).tree(slots)
    assert tree == {"and": [{"near": [0.0, 0.0], "distanceM": 1.0}, {"when": 0}]}
    assert slots[0]() is False


@pytest.mark.parametrize("bad,shown", [(0.0, "0.0"), (-1.0, "-1.0")])
def test_a_near_distance_must_be_positive(bad, shown):
    with pytest.raises(ValueError) as refused:
        Condition.near((1.0, 1.0), bad)
    assert str(refused.value) == _TABLE["messages"]["nearDistance"].format(value=shown)


def test_a_condition_refuses_python_s_own_and_or_and_not():
    near = Condition.near((1.0, 1.0), 1.0)
    with pytest.raises(TypeError) as refused:
        bool(near)
    assert "& | ~" in str(refused.value) and ".and_()" in str(refused.value)
    with pytest.raises(TypeError):
        near and Condition.inside("z")


def test_a_chain_is_one_node_and_a_check_read_twice_one_slot():
    ready = lambda: True  # noqa: E731
    chain = Condition.when(ready).and_(Condition.inside("z")).and_(ready)
    slots: list = []
    assert chain.tree(slots) == {"and": [{"when": 0}, {"inside": "z"}, {"when": 0}]}
    assert slots == [ready]
