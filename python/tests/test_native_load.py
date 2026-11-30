"""the native-load failure message must be actionable: list every path that
was searched and say what a missing library means on a robot vs a dev box."""

from __future__ import annotations

from pathlib import Path


def test_load_failure_message_lists_search_paths_and_remedies() -> None:
    from tempo._native import _search_failure_message

    msg = _search_failure_message(
        "libtempo_core.so", [Path("/deploy/tempo"), Path("/repo/rust/target/release")]
    )
    assert "libtempo_core.so" in msg
    assert "/deploy/tempo" in msg.replace("\\", "/")
    assert "/repo/rust/target/release" in msg.replace("\\", "/")
    assert "robot" in msg.lower(), "must explain the on-robot failure mode"
    assert "roboRIO" in msg, "must name the roboRIO target"
    assert "Systemcore" in msg, "must name the Systemcore target"
    assert "cargo build" in msg, "must give the dev-box fix"


def test_the_roborio_library_loads_on_a_roborio_only(tmp_path, monkeypatch) -> None:
    """the py3-none-any wheel carries only the roboRIO library, under
    tempo/native/roborio/; off a roboRIO it names the platform it has no build for."""
    import ctypes

    import pytest

    from tempo import _native

    (tmp_path / "libtempo_core.so").write_bytes(b"")
    monkeypatch.setattr(_native, "_ROBORIO_DIR", tmp_path)
    monkeypatch.setattr(_native.sys, "platform", "linux")
    monkeypatch.setattr(_native, "_on_roborio", lambda: False)
    with pytest.raises(OSError, match="no native library for this computer"):
        _native._load_library()
    loaded = []
    monkeypatch.setattr(_native, "_on_roborio", lambda: True)
    monkeypatch.setattr(ctypes, "CDLL", lambda path: loaded.append(path) or path)
    assert _native._load_library() == str(tmp_path / "libtempo_core.so")
    assert loaded == [str(tmp_path / "libtempo_core.so")]
