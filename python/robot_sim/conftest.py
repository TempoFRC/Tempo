"""whole-robot simulation tests: real robot programs on RobotPy's HAL
simulation, with the RobotPy and Tempo a team installs.

Which Tempo the tests import is ``TEMPO_SIM_TEMPO``:

- ``source`` (the default): this checkout's ``python/tempo`` and the release
  core in ``rust/target/release``.
- ``installed``: the ``robotpy-tempo`` installed in the interpreter, such as a
  wheel from ``python/build-wheels.sh``. Run it with ``python -I`` from outside
  ``python/`` so the checkout cannot shadow the install; the session fails if
  ``tempo`` resolves inside this checkout.

Routes plan in replay mode (``TEMPO_PLANNING_MODE=replay``): each plan is made
in the loop that needs it, so a run does not depend on how fast the planning
workers finish against the simulated clock. A test marked
``background_planning`` runs with the robot's own mode, planning on workers
beside the loop, and asserts only what holds however long a plan takes.

Each test runs in a fresh interpreter: a robot program owns process-wide
state (the HAL, NetworkTables, the command scheduler, Tempo's configuration),
and a second robot in one process would inherit the first one's. The parent
session collects the tests and runs each one as a child pytest, at most
``TEMPO_SIM_JOBS`` at a time (default: half the CPUs, at most 4), and reports
the child's results as its own.
"""

from __future__ import annotations

import json
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor

import pytest

_HERE = pathlib.Path(__file__).resolve().parent
_PYTHON = _HERE.parent
_REPOSITORY = _PYTHON.parent
_CHILD_RESULT = "TEMPO_SIM_CHILD_RESULT"

_BACKGROUND = "TEMPO_SIM_BACKGROUND"
if not os.environ.get(_BACKGROUND):
    os.environ["TEMPO_PLANNING_MODE"] = "replay"

_MODE = os.environ.get("TEMPO_SIM_TEMPO", "source")
if _MODE not in ("source", "installed"):
    raise pytest.UsageError(f"TEMPO_SIM_TEMPO must be source or installed, not {_MODE!r}")

if _MODE == "source":
    sys.path.insert(0, str(_PYTHON))
sys.path.insert(0, str(_HERE))
sys.path.insert(0, str(_HERE / "robots"))

pytest.importorskip("commands2", reason="the robot simulation needs robotpy[commands2]")

import tempo  # noqa: E402

_TEMPO_FILE = pathlib.Path(tempo.__file__).resolve()
_FROM_CHECKOUT = _PYTHON / "tempo" in _TEMPO_FILE.parents
if _MODE == "source" and not _FROM_CHECKOUT:
    raise RuntimeError(f"TEMPO_SIM_TEMPO=source imported tempo from {_TEMPO_FILE}")
if _MODE == "installed" and _FROM_CHECKOUT:
    raise RuntimeError(
        f"TEMPO_SIM_TEMPO=installed imported this checkout's tempo ({_TEMPO_FILE}); "
        "run `python -I -m pytest <path>/robot_sim` from outside python/")


def pytest_report_header(config):
    import wpilib
    from tempo import _native
    return [f"tempo: {_TEMPO_FILE.parent} ({_MODE})",
            f"native: {_native._lib._name}",
            f"robotpy wpilib: {wpilib.__version__}"]


def _jobs() -> int:
    configured = os.environ.get("TEMPO_SIM_JOBS")
    if configured:
        return max(1, int(configured))
    return max(1, min(4, (os.cpu_count() or 2) // 2))


#: wall-clock limit for one test's interpreter.
_CHILD_TIMEOUT_S = float(os.environ.get("TEMPO_SIM_TIMEOUT", "300"))


class _ChildReports:
    """in a child interpreter: write every report of the one test it runs to
    the file the parent named."""

    def __init__(self, path: str) -> None:
        self.path = path
        self.reports: list = []

    @pytest.hookimpl
    def pytest_runtest_logreport(self, report):
        self.reports.append(self._config.hook.pytest_report_to_serializable(
            config=self._config, report=report))
        with open(self.path, "w", encoding="utf-8") as out:
            json.dump(self.reports, out)

    @pytest.hookimpl
    def pytest_configure(self, config):
        self._config = config


def pytest_sessionfinish(session, exitstatus):
    session.config._tempo_sim_exit = int(exitstatus)


def pytest_unconfigure(config):
    """a child ends here, without interpreter teardown: the robot it ran may
    still hold HAL notifiers and threads that teardown would wait on."""
    if os.environ.get(_CHILD_RESULT):
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(getattr(config, "_tempo_sim_exit", 1))


def pytest_configure(config):
    config.addinivalue_line(
        "markers", "background_planning: plan on Tempo's workers beside the loop, as a "
        "robot does, instead of in replay mode")
    path = os.environ.get(_CHILD_RESULT)
    if path:
        plugin = _ChildReports(path)
        plugin.pytest_configure(config)
        config.pluginmanager.register(plugin, "tempo-sim-child")


def _child_command(item) -> list:
    command = [sys.executable]
    if sys.flags.isolated:
        command.append("-I")
    nodeid = str(item.config.rootpath / item.nodeid)
    command += ["-m", "pytest", nodeid, "-q", "-p", "no:cacheprovider",
                "--rootdir", str(item.config.rootpath), "-o", "console_output_style=classic"]
    for option in ("-s", "--capture=no"):
        if option in item.config.invocation_params.args:
            command.append(option)
    return command


def _run_child(item) -> tuple:
    descriptor, result_path = tempfile.mkstemp(prefix="tempo-sim-", suffix=".json")
    os.close(descriptor)
    environment = dict(os.environ)
    environment[_CHILD_RESULT] = result_path
    if item.get_closest_marker("background_planning") is not None:
        environment[_BACKGROUND] = "1"
        environment.pop("TEMPO_PLANNING_MODE", None)
    # the robot's working directory, where WPILib writes data logs and
    # NetworkTables its persistent file.
    workdir = tempfile.mkdtemp(prefix="tempo-sim-robot-")
    started = time.time()
    try:
        completed = subprocess.run(
            _child_command(item), cwd=workdir, env=environment,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=_CHILD_TIMEOUT_S)
        output, code = completed.stdout.decode(errors="replace"), completed.returncode
    except subprocess.TimeoutExpired as expired:
        output = (expired.stdout or b"").decode(errors="replace")
        code = None
    try:
        with open(result_path, encoding="utf-8") as reports:
            data = json.load(reports)
    except (OSError, ValueError):
        data = []
    finally:
        os.unlink(result_path)
        shutil.rmtree(workdir, ignore_errors=True)
    return data, output, code, started


def pytest_runtestloop(session):
    if os.environ.get(_CHILD_RESULT):
        return None
    if session.testsfailed and not session.config.option.continue_on_collection_errors:
        raise session.Interrupted(f"{session.testsfailed} errors during collection")
    if session.config.option.collectonly:
        return True
    config = session.config
    with ThreadPoolExecutor(max_workers=_jobs()) as pool:
        futures = [(item, pool.submit(_run_child, item)) for item in session.items]
        for item, future in futures:
            data, output, code, started = future.result()
            config.hook.pytest_runtest_logstart(nodeid=item.nodeid, location=item.location)
            reports = [config.hook.pytest_report_from_serializable(config=config, data=d)
                       for d in data]
            for report in reports:
                # a skip's (path, line, reason) arrives as a list through JSON.
                if report.skipped and isinstance(report.longrepr, list):
                    report.longrepr = tuple(report.longrepr)
            finished = any(r.when == "teardown" for r in reports)
            for report in reports:
                config.hook.pytest_runtest_logreport(report=report)
            if not finished:
                reason = ("timed out" if code is None
                          else f"exited with code {code} before its teardown")
                report = pytest.TestReport(
                    nodeid=item.nodeid, location=item.location, keywords=item.keywords,
                    outcome="failed", longrepr=f"the test's interpreter {reason}\n{output}",
                    when="call", sections=[], duration=time.time() - started,
                    start=started, stop=time.time())
                config.hook.pytest_runtest_logreport(report=report)
            config.hook.pytest_runtest_logfinish(nodeid=item.nodeid, location=item.location)
            if session.shouldfail or session.shouldstop:
                break
    return True


@pytest.fixture
def capfd(capfd):
    """``capfd`` with a ``readouterr`` that first prints the lines Tempo's
    console thread still holds, so a test reads every line the robot said
    before it looked, however long the thread has had."""
    from tempo import _console
    read = capfd.readouterr

    def readouterr():
        _console.flush()
        return read()

    capfd.readouterr = readouterr
    return capfd


@pytest.fixture
def sim_factory(request):
    """builds a :class:`harness.RobotSim` and stops it after the test."""
    from harness import RobotSim

    built = []

    def make(robot_class, **options) -> RobotSim:
        sim = RobotSim(robot_class, **options)
        built.append(sim)
        return sim

    yield make
    for sim in built:
        sim.stop()


@pytest.fixture
def repository() -> pathlib.Path:
    return _REPOSITORY
