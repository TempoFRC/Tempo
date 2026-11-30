"""a symmetry-derived pack loads via the plain tempo_load_pack FFI call."""

from __future__ import annotations

from pathlib import Path

import pytest

from tempo.game_pack import GamePack

_REPO = Path(__file__).resolve().parents[2]
_V2_PACK = _REPO / "tests" / "fixtures" / "planning" / "fields" / "rebuilt2026Derived.toml"


@pytest.mark.skipif(not _V2_PACK.exists(), reason="v2 field fixture missing")
def test_v2_pack_loads(tmp_path: Path) -> None:
    import shutil

    pack_path = tmp_path / "rebuilt2026Derived.toml"
    shutil.copyfile(_V2_PACK, pack_path)
    pack = GamePack.load(pack_path)
    try:
        assert pack.field_length_m() > 0
    finally:
        pack.close()
