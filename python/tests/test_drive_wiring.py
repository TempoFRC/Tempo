"""``Tempo.configure(get_pose, reset_pose, get_robot_relative_speeds,
drive_robot_relative, config[, is_red_alliance][, drive_subsystem])`` installs
the config and binds the drivetrain in the order Java's ``Tempo.configure``
takes them. A call without a subsystem binds a stand-in no other command names.
The measured-speeds callable is required: a missing, None or uncallable argument
is refused by name before anything is installed. ``Tempo.configure(config[,
is_red_alliance])`` installs the config alone."""

import pytest

pytest.importorskip("wpimath")

from tempo import Alliance, Tempo  # noqa: E402
from tempo.tempo_facade import _Drivetrain as _StandIn  # noqa: E402
from tempo.wpi.setlist import Setlist  # noqa: E402

from .conftest import _make_test_config, requires_native  # noqa: E402

pytestmark = requires_native


@pytest.fixture(autouse=True)
def _unbound():
    Tempo.reset_for_testing()
    Setlist._reset_registry_for_testing()
    yield
    Setlist._reset_registry_for_testing()
    Tempo.reset_for_testing()


class _Calls:
    """four callables that each record their name when called."""

    def __init__(self):
        self.heard = []

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        return lambda *args: self.heard.append(name)


def _drive_heard(calls):
    """which callable each bound slot reaches: pose getter, pose setter,
    drive, measured speeds."""
    drive_subsystem, pose_getter, pose_setter, output = Setlist._bindings
    for slot in (pose_getter, lambda: pose_setter(None), lambda: output.output((0.0, 0.0, 0.0)),
                 Setlist._robot_relative_speeds):
        slot()
    return drive_subsystem, calls.heard


def test_the_full_call_installs_the_config_and_binds_the_subsystem():
    calls = _Calls()
    drive = object()
    config = _make_test_config()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, config, drive)
    assert Tempo.config() is config and Tempo.is_ready()
    subsystem, heard = _drive_heard(calls)
    assert subsystem is drive
    assert heard == ["pose", "reset", "drive", "speeds"]


def test_a_call_without_a_subsystem_binds_a_stand_in():
    calls = _Calls()
    config = _make_test_config()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, config)
    assert Tempo.config() is config
    subsystem, heard = _drive_heard(calls)
    assert isinstance(subsystem, _StandIn)
    assert heard == ["pose", "reset", "drive", "speeds"]


def test_the_arguments_read_by_name():
    calls = _Calls()
    drive = object()
    config = _make_test_config()
    Tempo.configure(
        config=config, drive_subsystem=drive, drive_robot_relative=calls.drive,
        get_robot_relative_speeds=calls.speeds, reset_pose=calls.reset, get_pose=calls.pose)
    assert Tempo.config() is config
    subsystem, heard = _drive_heard(calls)
    assert subsystem is drive
    assert heard == ["pose", "reset", "drive", "speeds"]


def test_a_callable_commands2_subsystem_is_bound_as_the_subsystem():
    commands2 = pytest.importorskip("commands2")

    class CallableDrive(commands2.Subsystem):
        def __call__(self):
            return None

    calls = _Calls()
    drive = CallableDrive()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(), drive)
    subsystem, heard = _drive_heard(calls)
    assert subsystem is drive
    assert heard == ["pose", "reset", "drive", "speeds"]


def test_the_check_and_the_subsystem_bind_together():
    calls = _Calls()
    drive = object()
    config = _make_test_config()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, config,
                    lambda: True, drive)
    assert Tempo.config() is config
    assert Tempo._live_alliance() == Alliance.RED
    subsystem, heard = _drive_heard(calls)
    assert subsystem is drive
    assert heard == ["pose", "reset", "drive", "speeds"]


def test_the_check_without_a_subsystem_binds_a_stand_in():
    calls = _Calls()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(),
                    lambda: False)
    assert Tempo._live_alliance() == Alliance.BLUE
    subsystem, heard = _drive_heard(calls)
    assert isinstance(subsystem, _StandIn)
    assert heard == ["pose", "reset", "drive", "speeds"]


def test_a_subsystem_alone_leaves_the_driver_station_in_charge():
    calls = _Calls()
    drive = object()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(), drive)
    assert Tempo._alliance_check() is None
    assert Setlist._bindings[0] is drive


def test_a_sixth_argument_of_none_is_no_subsystem():
    calls = _Calls()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(), None)
    assert Tempo._alliance_check() is None
    assert isinstance(Setlist._bindings[0], _StandIn)


def test_the_check_and_the_subsystem_read_by_name():
    calls = _Calls()
    drive = object()
    Tempo.configure(
        calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(),
        drive_subsystem=drive, is_red_alliance=lambda: True)
    assert Tempo._live_alliance() == Alliance.RED
    assert Setlist._bindings[0] is drive


def test_a_positional_subsystem_takes_the_check_by_name():
    calls = _Calls()
    drive = object()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(),
                    drive, is_red_alliance=lambda: True)
    assert Tempo._live_alliance() == Alliance.RED
    assert Setlist._bindings[0] is drive


def test_a_callable_subsystem_takes_a_check_before_it():
    commands2 = pytest.importorskip("commands2")

    class CallableDrive(commands2.Subsystem):
        def __call__(self):
            return None

    calls = _Calls()
    drive = CallableDrive()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(),
                    lambda: True, drive)
    assert Tempo._live_alliance() == Alliance.RED
    assert Setlist._bindings[0] is drive


def test_a_second_full_call_without_the_check_reads_the_driver_station():
    calls = _Calls()
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(),
                    lambda: True, object())
    assert Tempo._live_alliance() == Alliance.RED
    Tempo.configure(calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(),
                    object())
    assert Tempo._alliance_check() is None
    assert Tempo._live_alliance() == Alliance.from_driver_station()


def test_the_config_alone_installs_it_and_binds_no_drivetrain():
    config = _make_test_config()
    Tempo.configure(config)
    assert Tempo.config() is config
    assert not Setlist.is_configured()
    Tempo.configure(config=config)
    assert Tempo.config() is config
    assert not Setlist.is_configured()


def _refused(match, *args, **kwargs):
    with pytest.raises(TypeError, match=match) as refusal:
        Tempo.configure(*args, **kwargs)
    assert str(refusal.value).startswith("[Tempo] Tempo.configure(...) ")
    assert not Tempo.is_ready(), "a refused call installs no config"
    assert not Setlist.is_configured(), "a refused call binds no drivetrain"


def test_measured_speeds_of_none_are_refused_by_name():
    calls = _Calls()
    _refused("is missing get_robot_relative_speeds",
             calls.pose, calls.reset, None, calls.drive, _make_test_config())
    _refused("is missing get_robot_relative_speeds",
             get_pose=calls.pose, reset_pose=calls.reset, drive_robot_relative=calls.drive,
             config=_make_test_config())


def test_an_uncallable_argument_is_refused_by_name():
    calls = _Calls()
    _refused("takes a callable for drive_robot_relative; got int",
             calls.pose, calls.reset, calls.speeds, 3, _make_test_config())
    _refused("takes a callable for get_pose; got object",
             object(), calls.pose, calls.reset, calls.drive, _make_test_config())


def test_a_wrong_argument_count_is_refused_with_the_forms():
    calls = _Calls()
    forms = (r"configure\(get_pose, reset_pose, get_robot_relative_speeds,"
             r" drive_robot_relative, config\[, is_red_alliance\]\[, drive_subsystem\]\)"
             r" and configure\(config\[, is_red_alliance\]\)")
    _refused(forms, calls.pose, calls.reset, calls.drive, _make_test_config())
    _refused("is missing config", calls.pose, calls.reset, calls.drive, _make_test_config())
    _refused("is missing reset_pose", calls.pose)
    _refused("is missing get_pose")
    _refused("takes at most seven arguments; got 8",
             calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(), calls.pose,
             object(), object())


def test_an_unknown_or_repeated_name_is_refused():
    calls = _Calls()
    _refused("has no argument named robot_relative_speeds",
             calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(),
             robot_relative_speeds=calls.speeds)
    _refused("got config twice",
             calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(),
             config=_make_test_config())


def test_a_check_that_cannot_be_called_is_refused_by_name():
    calls = _Calls()
    wired = (calls.pose, calls.reset, calls.speeds, calls.drive)
    _refused("takes a callable for is_red_alliance; got object",
             *wired, _make_test_config(), object(), object())
    _refused("takes a callable for is_red_alliance; got NoneType",
             *wired, _make_test_config(), None, object())
    _refused("takes a callable for is_red_alliance; got NoneType",
             *wired, _make_test_config(), is_red_alliance=None)
    _refused("takes a callable for is_red_alliance; got bool",
             *wired, _make_test_config(), object(), is_red_alliance=True)


def test_a_subsystem_class_is_refused_rather_than_read_as_a_check():
    class Drive:
        pass

    calls = _Calls()
    _refused("takes a callable for is_red_alliance; got the class Drive",
             calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(), Drive)


def test_a_subsystem_in_the_check_position_is_refused():
    commands2 = pytest.importorskip("commands2")

    class CallableDrive(commands2.Subsystem):
        def __call__(self):
            return True

    calls = _Calls()
    _refused("takes a callable for is_red_alliance; got CallableDrive",
             calls.pose, calls.reset, calls.speeds, calls.drive, _make_test_config(),
             CallableDrive(), object())
    _refused("takes a callable for is_red_alliance; got CallableDrive",
             _make_test_config(), CallableDrive())


def test_a_check_or_a_subsystem_given_twice_is_refused():
    calls = _Calls()
    wired = (calls.pose, calls.reset, calls.speeds, calls.drive)
    _refused("got is_red_alliance twice",
             *wired, _make_test_config(), lambda: True, is_red_alliance=lambda: False)
    _refused("got drive_subsystem twice",
             *wired, _make_test_config(), object(), drive_subsystem=object())


def test_a_config_of_another_type_is_refused_by_name():
    calls = _Calls()
    _refused("takes a TempoConfig for config; got function",
             calls.pose, calls.reset, calls.speeds, calls.drive, calls.drive)
