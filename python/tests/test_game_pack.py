"""tests for GamePack loading and queries."""

from __future__ import annotations
import pytest
from .conftest import requires_native


@requires_native
def test_field_center(minimal_pack):
    center = minimal_pack.field_center()
    assert abs(center.x - 10.0) < 1e-9
    assert abs(center.y - 10.0) < 1e-9


@requires_native
def test_field_center_cached(minimal_pack):
    c1 = minimal_pack._center()
    c2 = minimal_pack._center()
    assert c1 is c2  # same object, cached


@requires_native
def test_default_avoid_mask_zero_for_minimal_pack(minimal_pack):
    # minimal pack has no avoid zones
    assert minimal_pack._default_avoid_mask_value() == 0


@requires_native
def test_avoid_zone_mask_not_found(minimal_pack):
    assert minimal_pack._avoid_zone_mask("nonexistent") == 0


_SYMMETRIC_AVOID_PACK = """
[meta]
name = "Symmetric avoid"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "{symmetry}"

[[regions]]
id = "keepOut"
shape = "rectangle"
minM = [3.0, 2.0]
maxM = [5.0, 6.0]
effect = "avoid"
enabled = {enabled}
"""


@requires_native
def test_avoid_zone_mask_names_the_derived_copy_too():
    # a symmetric pack holds the authored zone and its derived copy on the
    # other alliance half under one id, at two mask bits.
    from tempo.game_pack import GamePack
    pack = GamePack.from_toml(
        _SYMMETRIC_AVOID_PACK.format(symmetry="rotational", enabled="true"))
    try:
        assert pack.avoid_zone_count() == 2
        assert pack._avoid_zone_mask("keepOut") == 0b11
        assert pack._avoid_zone_mask("nope") == 0
    finally:
        pack.close()
    single = GamePack.from_toml(
        _SYMMETRIC_AVOID_PACK.format(symmetry="none", enabled="true"))
    try:
        assert single._avoid_zone_mask("keepOut") == 0b1
    finally:
        single.close()


@requires_native
@pytest.mark.parametrize("enabled,verb,expected", [
    ("true", "ignore", 0b00),
    ("false", "allow", 0b11),
])
def test_ignore_and_allow_switch_every_copy_of_a_zone(
        minimal_pack, monkeypatch, enabled, verb, expected):
    from tempo import Composer, Zone
    from tempo.game_pack import GamePack
    from tempo.tempo_facade import Tempo
    pack = GamePack.from_toml(
        _SYMMETRIC_AVOID_PACK.format(symmetry="rotational", enabled=enabled))
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
    try:
        assert pack._default_avoid_mask_value() == 0b11 & ~expected
        mask = pack._default_avoid_mask_value()
        composer = getattr(Composer.start_at(9.5, 4.0, 0.0), verb)(Zone.named("keepOut"))
        for operation in composer._pending_avoid_mask_ops:
            mask = operation(mask)
        assert mask == expected
    finally:
        pack.close()


@requires_native
def test_load_from_invalid_toml():
    from tempo.game_pack import GamePack
    from tempo.types import TempoException
    with pytest.raises(TempoException):
        GamePack.from_toml("this is not valid toml {{{")


@requires_native
def test_close_is_idempotent(minimal_pack):
    from tempo.game_pack import GamePack
    pack = GamePack.from_toml("""
[meta]
name = "X"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [5.0, 5.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
""")
    pack.close()
    pack.close()  # second close must not crash


@requires_native
def test_load_real_pack(tempo_pack):
    assert tempo_pack is not None
    # the centre is the pivot every alliance mirror turns about, so it has to
    # be the middle of the declared field, not merely somewhere on it.
    center = tempo_pack.field_center()
    assert center.x == pytest.approx(tempo_pack.field_length_m() / 2)
    assert center.y == pytest.approx(tempo_pack.field_width_m() / 2)


# size limit
#
# a pack is hand-authored and read off the deploy directory, and the core peaks
# at roughly 50x the input while parsing it. Without a limit a pack in the high
# single-digit megabytes OOM-kills the robot program rather than failing to
# load. See tempo.game_pack.MAX_PACK_BYTES.


def _padding(size: int) -> str:
    """Comment lines, so the padding costs the parser nothing to walk past."""
    line = "# padding to the size limit\n"
    return (line * (size // len(line) + 1))[:size]


@requires_native
def test_refuses_an_oversized_pack_string():
    from tempo.game_pack import GamePack, MAX_PACK_BYTES
    from tempo.types import TempoException
    with pytest.raises(TempoException, match="larger than the"):
        GamePack.from_toml(_padding(MAX_PACK_BYTES + 1))


@requires_native
def test_refuses_an_oversized_pack_file(tmp_path):
    from tempo.game_pack import GamePack, MAX_PACK_BYTES
    from tempo.types import TempoException
    path = tmp_path / "oversize.toml"
    path.write_text(_padding(MAX_PACK_BYTES + 1), encoding="utf-8")
    with pytest.raises(TempoException, match="larger than the"):
        GamePack.load(path)


@requires_native
def test_a_pack_exactly_at_the_limit_still_reaches_the_parser():
    # the limit is inclusive: exactly MAX_PACK_BYTES is handed on, and the
    # complaint that comes back is the parser's, not the size check's.
    from tempo.game_pack import GamePack, MAX_PACK_BYTES
    from tempo.types import TempoException
    with pytest.raises(TempoException) as caught:
        GamePack.from_toml(_padding(MAX_PACK_BYTES))
    message = str(caught.value)
    assert "larger than the" not in message, message
    assert "meta" in message, message


@requires_native
def test_a_refused_pack_names_its_source_in_the_shared_wording(tmp_path):
    from tempo.game_pack import GamePack
    from tempo.types import TempoException
    with pytest.raises(TempoException) as caught:
        GamePack.from_toml("not = [valid")
    assert str(caught.value).startswith(
        "[Tempo] failed to load game pack from the supplied TOML: ")
    file = tmp_path / "invalid.toml"
    file.write_text("not = [valid")
    with pytest.raises(TempoException) as caught:
        GamePack.load(file)
    assert str(caught.value).startswith(f"[Tempo] failed to load game pack from {file}: ")


@requires_native
def test_a_pack_closed_while_a_build_holds_it_stays_open_until_the_build_lets_it_go(
        minimal_pack):
    """closing a pack a route build holds leaves the native pack open until that
    build lets it go, as a pack Tempo replaces stays open: the build's helper
    thread can be inside a native call on it, and freeing the pack under that
    call writes into freed memory. Mirrors the Java RouteBuildTest."""
    import threading
    from tempo import _build_inputs
    from tempo.tempo_facade import Tempo

    inputs = _build_inputs.capture()
    assert inputs.pack is minimal_pack
    closed = threading.Event()
    answers = []

    def build():
        assert closed.wait(10)
        answers.append(Tempo.pack().avoid_zone_count())

    helper = threading.Thread(target=lambda: inputs.run(build))
    helper.start()
    try:
        minimal_pack.close()
        assert minimal_pack._handle, "close freed the pack a build still holds"
    finally:
        closed.set()
        helper.join(10)
    assert not helper.is_alive(), "the build never ended"
    assert answers == [0]
    assert not minimal_pack._handle, "the build let go and the closed pack stayed open"
