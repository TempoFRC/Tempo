"""The optional ``is_red_alliance`` check of ``Tempo.configure``: true is red,
false is blue, read each time; without one Tempo reads the Driver Station."""
import threading

import pytest

from tempo import (
    Alliance,
    RobotFootprint,
    Tempo,
    TempoConfig,
    MecanumConfigs,
    LimitsConfigs,
    TrajectoryConstraints,
    _build_inputs,
)


def _config():
    return (TempoConfig().with_mecanum(MecanumConfigs())
            .with_footprint(RobotFootprint.square(0.2))
            .with_limits(LimitsConfigs.of(TrajectoryConstraints(4.0, 3.0, 5.0, 0, 0))))


@pytest.fixture(autouse=True)
def _reset():
    Tempo.reset_for_testing()
    yield
    Tempo.reset_for_testing()


def _on_a_helper(inputs):
    """what a build running ``inputs`` on its own thread reads."""
    answers = []
    thread = threading.Thread(
        target=lambda: inputs.run(lambda: answers.append(Tempo._live_alliance())))
    thread.start()
    thread.join(10)
    assert not thread.is_alive()
    return answers[0]


def test_true_is_red_and_false_is_blue_each_time_it_is_read():
    red = [True]
    Tempo.configure(_config(), lambda: red[0])
    assert Tempo._live_alliance() == Alliance.RED
    red[0] = False
    assert Tempo._live_alliance() == Alliance.BLUE


def test_the_config_only_form_takes_the_check_by_position_or_name():
    config = _config()
    Tempo.configure(config, lambda: True)
    assert Tempo.config() is config._resolved()
    assert Tempo._live_alliance() == Alliance.RED
    Tempo.configure(config, is_red_alliance=lambda: False)
    assert Tempo._live_alliance() == Alliance.BLUE
    Tempo.configure(config=config, is_red_alliance=lambda: True)
    assert Tempo._live_alliance() == Alliance.RED


def test_a_second_configure_without_the_check_reads_the_driver_station():
    Tempo.configure(_config(), lambda: True)
    assert Tempo._live_alliance() == Alliance.RED
    Tempo.configure(_config())
    assert Tempo._alliance_check() is None
    assert Tempo._live_alliance() == Alliance.from_driver_station()


def test_a_reset_forgets_the_check():
    Tempo.configure(_config(), lambda: True)
    Tempo.reset_for_testing()
    assert Tempo._alliance_check() is None


@pytest.mark.parametrize("refused", [None, True, 1, "red", object(), TempoConfig])
def test_a_check_that_cannot_be_called_is_refused_before_anything_is_installed(refused):
    with pytest.raises(TypeError, match="is_red_alliance"):
        Tempo.configure(_config(), refused)
    with pytest.raises(TypeError, match="is_red_alliance"):
        Tempo.configure(_config(), is_red_alliance=refused)
    assert not Tempo.is_ready()
    assert Tempo._alliance_check() is None


def test_a_refused_check_leaves_the_installed_one_in_place():
    config = _config()
    check = lambda: True  # noqa: E731
    Tempo.configure(config, check)
    with pytest.raises(TypeError, match="is_red_alliance"):
        Tempo.configure(_config(), None)
    assert Tempo.config() is config._resolved()
    assert Tempo._alliance_check() is check


def test_a_lone_callable_is_the_full_forms_pose_getter():
    with pytest.raises(TypeError, match="is missing reset_pose"):
        Tempo.configure(lambda: None)
    assert not Tempo.is_ready()


def test_two_callables_are_the_full_forms_first_two_arguments():
    with pytest.raises(TypeError, match="is missing get_robot_relative_speeds"):
        Tempo.configure(lambda: None, lambda: True)
    assert not Tempo.is_ready()


def test_a_build_on_a_helper_thread_keeps_the_check_it_started_with():
    Tempo.configure(_config(), lambda: True)
    inputs = _build_inputs.capture()
    Tempo.configure(_config(), lambda: False)
    assert Tempo._live_alliance() == Alliance.BLUE
    assert _on_a_helper(inputs) == Alliance.RED


def test_a_second_build_of_the_same_work_keeps_the_check():
    Tempo.configure(_config(), lambda: True)
    inputs = _build_inputs.capture()
    again = inputs.again()
    Tempo.configure(_config(), lambda: False)
    assert _on_a_helper(inputs) == Alliance.RED
    assert _on_a_helper(again) == Alliance.RED


def test_a_build_started_without_a_check_keeps_reading_the_driver_station():
    Tempo.configure(_config())
    inputs = _build_inputs.capture()
    Tempo.configure(_config(), lambda: True)
    assert _on_a_helper(inputs) == Alliance.from_driver_station()


def test_a_live_config_rebuild_keeps_the_check():
    config = _config()
    check = lambda: True  # noqa: E731
    Tempo.configure(config, check)
    assert Tempo._install_live_config(
        Tempo.config(), _config().with_tolerance(0.1, 0.1)._resolved())
    assert Tempo._alliance_check() is check
    assert Tempo._live_alliance() == Alliance.RED
