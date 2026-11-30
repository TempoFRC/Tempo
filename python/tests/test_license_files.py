"""the package ships the CORE-MATH notice for the math ported into the Rust
core it loads, byte for byte the notice beside that core's sources, and the
copies of Tempo's licenses and notices kept beside the other packages match
their sources. The source-tree comparisons skip when the repository is absent,
as in a built sdist."""

from __future__ import annotations

from pathlib import Path

import pytest

import tempo

_PYTHON_ROOT = Path(__file__).parent.parent
_REPO_ROOT = _PYTHON_ROOT.parent
_CORE_MATH = _REPO_ROOT / "rust" / "core" / "LICENSES" / "core-math.txt"

needs_repo = pytest.mark.skipif(
    not _CORE_MATH.is_file(), reason="repository sources are not present"
)


def test_package_carries_the_core_math_notice() -> None:
    shipped = Path(tempo.__file__).parent / "LICENSES" / "core-math.txt"
    assert shipped.is_file()
    assert "CORE-MATH" in shipped.read_text(encoding="utf-8")


@needs_repo
def test_core_math_notice_matches_the_core_sources() -> None:
    shipped = Path(tempo.__file__).parent / "LICENSES" / "core-math.txt"
    assert shipped.read_bytes() == _CORE_MATH.read_bytes()


@needs_repo
@pytest.mark.parametrize("name", ["LICENSE-MIT", "LICENSE-APACHE"])
def test_package_license_copies_match_the_root(name: str) -> None:
    assert (_PYTHON_ROOT / name).read_bytes() == (_REPO_ROOT / name).read_bytes()


@needs_repo
def test_wasm_core_math_notice_matches_the_core_sources() -> None:
    wasm = _REPO_ROOT / "rust" / "wasm" / "LICENSE-CORE-MATH"
    assert wasm.read_bytes() == _CORE_MATH.read_bytes()
