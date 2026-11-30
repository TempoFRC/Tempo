"""tempo_command / tempo_sensor return what they mark and reject the wrong kind."""

from __future__ import annotations

import pytest

from tempo import tempo_command, tempo_sensor


def test_a_sensor_marker_returns_the_predicate_it_marks():
    def has_piece() -> bool:
        return True

    assert tempo_sensor(has_piece) is has_piece
    marked = tempo_sensor(lambda: False)
    assert marked() is False


def test_a_sensor_marker_decorates_a_function():
    @tempo_sensor
    def at_speed() -> bool:
        return True

    assert at_speed() is True


def test_a_sensor_marker_rejects_a_value_it_cannot_call():
    with pytest.raises(TypeError, match="zero-argument predicate; got bool"):
        tempo_sensor(True)


def test_a_command_marker_returns_the_command_it_marks():
    commands2 = pytest.importorskip("commands2")
    command = commands2.cmd.none()
    assert tempo_command(command) is command


def test_a_command_marker_rejects_something_that_is_not_a_command():
    pytest.importorskip("commands2")
    with pytest.raises(TypeError, match="marks a commands2.Command; got str"):
        tempo_command("intake")


def test_a_command_marker_decorates_a_factory_that_checks_what_it_makes():
    commands2 = pytest.importorskip("commands2")

    @tempo_command
    def score():
        return commands2.cmd.none()

    assert score.__name__ == "score"
    assert isinstance(score(), commands2.Command)

    @tempo_command
    def intake():
        pass

    with pytest.raises(TypeError, match="made a NoneType, not a commands2.Command"):
        intake()


def test_a_marked_function_must_take_no_arguments():
    with pytest.raises(TypeError, match="zero-argument function; eject takes speed"):
        @tempo_command
        def eject(speed):
            return speed

    with pytest.raises(TypeError, match="zero-argument function; ready takes self"):
        class Autos:
            @tempo_sensor
            def ready(self):
                return True


def test_a_command_marker_does_not_take_a_passed_function_for_a_factory():
    commands2 = pytest.importorskip("commands2")

    class Superstructure:
        def intake(self):
            return commands2.cmd.none()

    with pytest.raises(TypeError, match="marks a commands2.Command; got method"):
        tempo_command(Superstructure().intake)
    with pytest.raises(TypeError, match="marks a commands2.Command; got function"):
        tempo_command(lambda: commands2.cmd.none())


def test_a_function_passed_in_an_assignment_is_checked_as_a_command():
    pytest.importorskip("commands2")

    def make_intake():
        return None

    with pytest.raises(TypeError, match="marks a commands2.Command; got function"):
        intake = tempo_command(make_intake)  # noqa: F841


def test_a_marker_refuses_class_members_and_async_defs():
    with pytest.raises(TypeError, match="staticmethod sits in a class"):
        class Autos:
            @tempo_command
            @staticmethod
            def score():
                return None

    with pytest.raises(TypeError, match="async def ready returns a coroutine"):
        @tempo_sensor
        async def ready():
            return True
