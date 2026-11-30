"""the console thread that prints the lines a robot loop says. Mirrors the
``Console`` tests of the C++ ``test_background.cpp``."""

from __future__ import annotations

import os
import select
import signal
import subprocess
import sys
import threading
import time

import pytest

from tempo import _console

from .conftest import requires_native


class _Recorder:
    """a stream that keeps each write with the thread that made it and, on
    Linux, that thread's scheduling policy and nice value."""

    def __init__(self) -> None:
        self.writes = []
        self.entered = threading.Event()
        self.release = threading.Event()
        self.release.set()

    def write(self, text: str) -> None:
        self.entered.set()
        self.release.wait(10)
        self.writes.append((threading.current_thread().name, text, _scheduling()))

    def flush(self) -> None:
        pass

    def await_writes(self, count: int) -> list:
        deadline = time.monotonic() + 10.0
        while len(self.writes) < count and time.monotonic() < deadline:
            time.sleep(0.005)
        return self.writes


def _scheduling():
    """(policy, nice) of the calling thread from /proc; None off Linux."""
    try:
        with open("/proc/thread-self/stat", encoding="ascii") as stat:
            fields = stat.read().rsplit(")", 1)[1].split()
    except OSError:
        return None
    return int(fields[38]), int(fields[16])


@pytest.fixture
def console():
    """a console with no thread started, and none left behind."""
    _console._reset_for_testing()
    yield _console
    _console.set_quiet(False)
    _console._reset_for_testing()


# a line handed to the console prints with no write by the thread that handed
# it over: this thread only waits, and the lines arrive, in the order they
# were handed over, from the console thread, which runs under SCHED_BATCH at
# nice 19 as Java's TempoConsole does.
@requires_native
def test_a_line_prints_from_the_console_thread_below_the_loop(console):
    stream = _Recorder()
    console.say("[Tempo] first", file=stream)
    console.say("[Tempo]", "second,", 2, file=stream)
    console.say("[Tempo] third", file=stream)
    writes = stream.await_writes(3)
    assert [text for _, text, _ in writes] == [
        "[Tempo] first\n", "[Tempo] second, 2\n", "[Tempo] third\n"]
    assert {thread for thread, _, _ in writes} == {"TempoConsole"}
    if sys.platform == "linux":
        assert {scheduling for _, _, scheduling in writes} == {(3, 19)}
    time.sleep(0.1)
    assert len(stream.writes) == 3, "a line printed twice"


def test_prepare_starts_the_thread_with_no_line(console):
    assert console._thread is None
    console.prepare()
    assert console._thread.name == "TempoConsole"
    assert console._thread.is_alive()


# the handoff appends and returns: it never waits for a write the console
# thread is in the middle of.
def test_a_line_is_handed_over_while_the_console_thread_is_writing(console):
    stream = _Recorder()
    stream.release.clear()
    console.say("[Tempo] first", file=stream)
    assert stream.entered.wait(10)
    console.say("[Tempo] second", file=stream)
    assert stream.writes == []
    stream.release.set()
    assert [text for _, text, _ in stream.await_writes(2)] == [
        "[Tempo] first\n", "[Tempo] second\n"]


# a quiet console drops every line but a fatal one, as the line is handed
# over; a flush prints what waits on the calling thread.
def test_a_quiet_console_keeps_only_fatal_lines(console, capsys):
    console.set_quiet(True)
    console.say("[Tempo] dropped", file=sys.stderr)
    console.say("[Tempo] dropped too")
    console.fatal("[Tempo] the auto ended")
    console.set_quiet(False)
    printed = capsys.readouterr()
    assert printed.err == "[Tempo] the auto ended\n"
    assert printed.out == ""


def test_a_flush_prints_on_the_calling_thread(console, monkeypatch):
    monkeypatch.setattr(console, "POLL_S", 60.0)
    stream = _Recorder()
    console.prepare()
    time.sleep(0.05)
    console.say("[Tempo] waiting", file=stream)
    console.flush()
    assert [(thread, text) for thread, text, _ in stream.writes] == [
        (threading.current_thread().name, "[Tempo] waiting\n")]


def test_a_line_prints_where_it_is_said_when_no_thread_starts(console, monkeypatch):
    def refuse(self):
        raise RuntimeError("can't start new thread")

    monkeypatch.setattr(threading.Thread, "start", refuse)
    stream = _Recorder()
    console.say("[Tempo] said", file=stream)
    console.fatal("[Tempo] the auto ended")
    assert [(thread, text) for thread, text, _ in stream.writes] == [
        (threading.current_thread().name, "[Tempo] said\n")]


def test_a_line_said_as_the_interpreter_exits_prints_where_it_is_said(console):
    stream = _Recorder()
    console.prepare()
    console._exiting()
    console.say("[Tempo] said", file=stream)
    assert [(thread, text) for thread, text, _ in stream.writes] == [
        (threading.current_thread().name, "[Tempo] said\n")]


def test_a_configure_time_line_prints_where_it_is_said(console, monkeypatch):
    monkeypatch.setattr(console, "POLL_S", 60.0)
    stream = _Recorder()
    console.prepare()
    console.say_here("[Tempo] field prebake skipped: no reason", file=stream)
    assert {thread for thread, _, _ in stream.writes} == {threading.current_thread().name}
    assert "".join(text for _, text, _ in stream.writes) == (
        "[Tempo] field prebake skipped: no reason\n")


# a program that ends before the console thread next looks still prints what
# its last loop said, in order, on both streams.
def test_lines_still_waiting_print_as_the_interpreter_exits():
    program = (
        "import sys\n"
        "from tempo import _console\n"
        "_console.POLL_S = 60.0\n"
        "_console.prepare()\n"
        "_console.say('[Tempo] first', file=sys.stderr)\n"
        "_console.say('[Tempo] on standard output')\n"
        "_console.fatal('[Tempo] second')\n")
    ran = subprocess.run([sys.executable, "-c", program], capture_output=True, text=True,
                         timeout=60)
    assert ran.returncode == 0, ran.stderr
    assert ran.stderr == "[Tempo] first\n[Tempo] second\n"
    assert ran.stdout == "[Tempo] on standard output\n"


class _PipeStream:
    """a stream that writes to a file descriptor at once."""

    def __init__(self, descriptor: int) -> None:
        self.descriptor = descriptor

    def write(self, text: str) -> None:
        os.write(self.descriptor, text.encode())

    def flush(self) -> None:
        pass


def _forked_child_says(console, work) -> bytes:
    """fork, run ``work(stream)`` in the child with a stream the parent reads, end the
    child through ``os._exit``, and return what it wrote within ten seconds; the child is
    killed if it has not ended by then."""
    read_end, write_end = os.pipe()
    child = os.fork()
    if child == 0:
        status = 1
        try:
            os.close(read_end)
            work(_PipeStream(write_end))
            status = 0
        finally:
            os._exit(status)
    os.close(write_end)
    said = b""
    deadline = time.monotonic() + 10.0
    try:
        while time.monotonic() < deadline:
            ready, _, _ = select.select([read_end], [], [], max(0.0, deadline - time.monotonic()))
            if not ready:
                break
            chunk = os.read(read_end, 4096)
            if not chunk:
                break
            said += chunk
    finally:
        os.close(read_end)
        done, _ = os.waitpid(child, os.WNOHANG)
        if done == 0:
            os.kill(child, signal.SIGKILL)
            os.waitpid(child, 0)
    return said


def forks(test):
    """a test that forks: Linux only, and CPython's warning about forking a process with
    threads is what the test is about."""
    test = pytest.mark.filterwarnings("ignore:.*multi-threaded.*:DeprecationWarning")(test)
    return pytest.mark.skipif(not hasattr(os, "fork") or sys.platform != "linux",
                              reason="needs os.fork on Linux")(test)


# a forked child has no console thread, so a line it says prints where it is
# said, a fatal one included, and reaches the console although the child ends
# through os._exit; the lines the parent had waiting stay the parent's.
@forks
def test_a_forked_child_prints_its_own_lines_where_they_are_said(console, monkeypatch):
    monkeypatch.setattr(console, "POLL_S", 60.0)
    console.prepare()
    time.sleep(0.05)
    parents = _Recorder()
    console.say("[Tempo] the parent's line", file=parents)

    def child(stream):
        console.say("[Tempo] the child's line", file=stream)
        monkeypatch.setattr(sys, "stderr", stream)
        console.fatal("[Tempo] the child's auto ended")

    assert _forked_child_says(console, child) == (
        b"[Tempo] the child's line\n[Tempo] the child's auto ended\n")
    assert parents.writes == []
    console.flush()
    assert [text for _, text, _ in parents.writes] == ["[Tempo] the parent's line\n"]


# the console thread may be inside a write, holding the printing lock, as the
# process forks: the child prints and flushes without waiting on that lock.
@forks
def test_a_child_forked_during_a_write_does_not_wait_on_the_parents_lock(console):
    blocked = _Recorder()
    blocked.release.clear()
    console.say("[Tempo] the parent's line", file=blocked)
    assert blocked.entered.wait(10)

    def child(stream):
        console.say("[Tempo] the child's line", file=stream)
        console.flush()

    try:
        assert _forked_child_says(console, child) == b"[Tempo] the child's line\n"
    finally:
        blocked.release.set()
    assert [text for _, text, _ in blocked.await_writes(1)] == ["[Tempo] the parent's line\n"]


# a forked child that configures Tempo gets a console thread of its own.
@forks
def test_a_forked_child_that_prepares_gets_its_own_console_thread(console):
    console.prepare()

    def child(stream):
        console.prepare()
        console.say("[Tempo] the child's line", file=_Recorder())
        thread = console._thread
        stream.write(f"{thread is not None and thread.is_alive()}\n")

    assert _forked_child_says(console, child) == b"True\n"
