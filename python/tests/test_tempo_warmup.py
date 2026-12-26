"""``Tempo.warmup()`` builds and ticks throwaway routes on a background
thread, as Java's ``Tempo.warmup()`` does, and never fails its caller."""

from __future__ import annotations

import pytest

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


class _Field:
    def __init__(self, center):
        self.is_rotationally_symmetric = lambda: center
        self.field_length_m, self.field_width_m = lambda: 16.0, lambda: 8.0


@pytest.mark.parametrize("center, low", [(False, (0.0, 0.0)), (True, (-8.0, -4.0))])
def test_probes_are_measured_from_the_packs_own_origin(center, low):
    for fx, fy in _warmup._PROBES:
        x, y, dx, dy = _warmup._probe_hop(_Field(center), (fx, fy))
        assert (x - low[0], y - low[1]) == pytest.approx((fx * 16.0, fy * 8.0))
        middle = (low[0] + 8.0, low[1] + 4.0)
        assert dx * (middle[0] - x) >= 0 and dy * (middle[1] - y) >= 0, "the hop heads for the middle"


@requires_native
def test_warmup_before_configure_says_it_skipped_and_returns(capsys):
    Tempo.reset_for_testing()
    Tempo.warmup()
    import threading
    for thread in threading.enumerate():
        if thread.name == "TempoWarmup":
            thread.join(10.0)
    assert "[Tempo] warmup skipped:" in capsys.readouterr().out
