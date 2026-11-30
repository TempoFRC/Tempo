import pytest

import tempo


def test_core_package_declared_exports_resolve():
    missing = [
        name for name in tempo.__all__
        if name not in ("Setlist", "Step", "DriveStep") and not hasattr(tempo, name)
    ]
    assert not missing, f"Unresolved public exports: {missing}"


def test_wildcard_import_resolves_every_export_including_lazy_setlist():
    pytest.importorskip("commands2")
    from tempo.wpi import DriveStep, Setlist, Step

    namespace = {}
    exec("from tempo import *", namespace)

    assert namespace["Setlist"] is Setlist
    assert namespace["Step"] is Step
    assert namespace["DriveStep"] is DriveStep
    assert set(namespace) - {"__builtins__"} == set(tempo.__all__)
    for name in tempo.__all__:
        assert namespace[name] is getattr(tempo, name)
