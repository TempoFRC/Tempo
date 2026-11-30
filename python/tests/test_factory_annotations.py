"""a hook annotated to return a command is a command factory from the freeze,
whatever form the annotation takes. This module has no
``from __future__ import annotations``, so each annotation below is the class
itself, as in a robot module written without it: commands2's ``Command``, or a
team's own subclass of it."""

import pytest

pytest.importorskip("commands2")

import commands2  # type: ignore[import]  # noqa: E402

from tempo import Setlist  # noqa: E402
from tempo._geometry import _Point  # noqa: E402

from ._robotpy import UserCommand, UserSubsystem, cmd  # noqa: E402
from ._setlist_harness import harness  # noqa: F401,E402  (fixture)
from .test_command_workflow import _ACCEPTANCE, _route  # noqa: E402


class _Shot(UserCommand):
    pass


class _Shooter(UserSubsystem):
    def __init__(self) -> None:
        super().__init__()
        self.made = 0

    def shoot_command(self) -> commands2.Command:
        self.made += 1
        return cmd("runOnce")(lambda: None, self)

    def shot(self) -> _Shot:
        self.made += 1
        return _Shot()


@pytest.mark.parametrize("factory", ["shoot_command", "shot"])
def test_a_class_annotation_fails_the_freeze_with_nothing_declared(harness, factory):
    shooter = _Shooter()
    route = _route().to(_Point(4.0, 2.0)).run(0.8, getattr(shooter, factory))
    with pytest.raises(ValueError) as refused:
        Setlist.named("factory").drive(route)._requirements_for_testing()
    expected = _ACCEPTANCE["factoryMessages"]["undeclaredAtFreeze"]["python"]
    assert str(refused.value) == expected.format(hook="run")
    assert shooter.made == 0, "nothing is made before it runs"
