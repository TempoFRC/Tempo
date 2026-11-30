"""the public Python API takes and returns wpimath geometry. Tempo's own pose,
point and speeds types are private, and no public name or export is one.

The banned names come from tests/fixtures/api/wpilibGeometry.json, which the
Java and C++ surface tests and the API snapshot extractor read too.
One check reads the tracked snapshot tests/fixtures/api/python.txt; the other
imports every public module, so a leak fails before the snapshot is
regenerated."""

from __future__ import annotations

import importlib
import json
import pkgutil
import re
from pathlib import Path

import tempo

_API = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api"


def _rule() -> dict:
    return json.loads((_API / "wpilibGeometry.json").read_text(encoding="utf-8"))[
        "bannedPublicTypes"
    ]["python"]


def _violates(line: str, rule: dict) -> bool:
    if any(line.startswith(prefix) for prefix in rule["exemptPrefixes"]):
        return False
    for name in rule["names"]:
        for m in re.finditer(r"(?<![A-Za-z0-9_])" + re.escape(name) + r"(?![A-Za-z0-9_])", line):
            if not any(line[: m.start()].endswith(q) for q in rule["allowedQualifiers"]):
                return True
    return False


def test_snapshot_names_no_tempo_geometry():
    rule = _rule()
    lines = (_API / "python.txt").read_text(encoding="utf-8").splitlines()
    bad = [line for line in lines if _violates(line, rule)]
    assert not bad, "public Python lines name a Tempo geometry type:\n  " + "\n  ".join(bad)


def _public_modules():
    yield tempo
    for info in pkgutil.walk_packages(tempo.__path__, "tempo."):
        if any(part.startswith("_") for part in info.name.split(".")[1:]):
            continue
        try:
            yield importlib.import_module(info.name)
        except ImportError:
            # a module whose optional dependency (robotpy) is missing has no
            # surface in this interpreter; the robotpy leg of run-suites.sh imports it.
            continue


def test_no_public_module_defines_or_exports_tempo_geometry():
    rule = _rule()
    bad = []
    for module in _public_modules():
        exported = set(getattr(module, "__all__", ()))
        for name, value in vars(module).items():
            if name.startswith("_"):
                continue
            owner = getattr(value, "__module__", "") or ""
            defined_here = isinstance(value, type) and owner.startswith("tempo")
            if (defined_here or name in exported) and _violates(name, rule):
                bad.append(f"{module.__name__}.{name}")
            if isinstance(value, type) and owner.startswith("tempo"):
                for member in vars(value):
                    if not member.startswith("_") and _violates(member, rule):
                        bad.append(f"{module.__name__}.{name}.{member}")
    assert not bad, "public Python names are Tempo geometry:\n  " + "\n  ".join(sorted(set(bad)))
