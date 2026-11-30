"""``Tempo.warmup()`` builds and ticks throwaway routes on a background
thread, as Java's ``Tempo.warmup()`` does, and never fails its caller."""

from __future__ import annotations

from tempo import Tempo, _warmup
from .conftest import _make_test_config, requires_native


@requires_native
def test_warmup_drives_throwaway_routes_quietly_on_a_background_thread(capsys, monkeypatch):
    Tempo.reset_for_testing()
    Tempo.configure(_make_test_config())
    rounds = []
    original = _warmup._round

    def counted(*args):
        drove = original(*args)
        rounds.append(drove)
        return drove

    monkeypatch.setattr(_warmup, "_round", counted)
    worker = _warmup.start()
    worker.join(60.0)
    assert not worker.is_alive()
    assert rounds and rounds[0], "the first probe spot plans and drives"
    assert len(rounds) == 1 + _warmup._MORE_ROUNDS
    out = capsys.readouterr()
    assert "[Tempo]" not in out.out + out.err, "a warm-up says nothing about its legs"
    Tempo.reset_for_testing()


@requires_native
def test_warmup_before_configure_says_it_skipped_and_returns(capsys):
    Tempo.reset_for_testing()
    Tempo.warmup()
    import threading
    for thread in threading.enumerate():
        if thread.name == "TempoWarmup":
            thread.join(10.0)
    assert "[Tempo] warmup skipped:" in capsys.readouterr().out
