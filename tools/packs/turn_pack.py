#!/usr/bin/env python3
"""Move a game pack between WPILib's two field frames.

WPILib 2026 and the 2027 alphas measure from the blue corner with +X toward red.
From 2027 beta 1, WPILib measures from the center of the field with +X toward
blue, which is the corner frame moved to the middle and turned a half turn:
x' = L/2 - x and y' = W/2 - y. The same turn takes a center pack with blue at +X
back to the corner. The arithmetic is decimal, so each written number is exact.

    python3 tools/packs/turn_pack.py pack.toml > turned.toml
"""

from __future__ import annotations

from decimal import Decimal
from pathlib import Path
import re
import sys

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10, which the Linux desktop build's Ubuntu 22.04 has
    tomllib = None

NUMBER = r"-?[0-9]+(?:\.[0-9]+)?"
PAIR = re.compile(rf"\[\s*({NUMBER})\s*,\s*({NUMBER})\s*\]")


def _text(value: Decimal) -> str:
    text = format(value.normalize(), "f")
    return "0" if text in ("-0", "0") else text


def _is_point(value) -> bool:
    return isinstance(value, list) and len(value) == 2 and all(type(v) in (int, float) for v in value)


def _check_turned(before: dict, after: dict, half: tuple[Decimal, Decimal]) -> None:
    """raise unless every coordinate of ``before`` is turned in ``after``: the
    line rewrite skips valid TOML such as ``[1.0, 2.0,]`` or a split array."""

    def turned(point) -> list[float]:
        return [float(h) - v for h, v in zip(half, point)]

    def same(a, b) -> bool:
        return len(a) == len(b) and all(abs(x - y) < 1e-9 for x, y in zip(a, b))

    for group in ("obstacles", "terrain", "regions"):
        for old, new in zip(before.get(group, []), after.get(group, []), strict=True):
            for key, value in old.items():
                points = [value] if _is_point(value) else value if isinstance(value, list) else []
                if not points:
                    continue
                other = {"minM": "maxM", "maxM": "minM"}.get(key, key)
                got = [new[other]] if _is_point(value) else new[other]
                if not key.endswith("M") or not all(_is_point(p) for p in points) or not all(
                        same(turned(p), q) for p, q in zip(points, got, strict=True)):
                    raise ValueError(f"{group} {old.get('id')!r}: cannot turn {key}. Write each point in "
                                     "meters on one line, as plain decimals: [1.25, 2.5]")


def turn_pack(text: str) -> str:
    """the same pack in the other frame, with its ``origin`` switched to match."""
    origin = re.search(r'^origin = "(alwaysBlue|fieldCenter)"$', text, re.M)
    if not origin:
        raise ValueError('the pack must set origin = "alwaysBlue" or "fieldCenter"')
    other = "fieldCenter" if origin.group(1) == "alwaysBlue" else "alwaysBlue"
    if re.search(r"^fieldCenterM\b", text, re.M):
        raise ValueError("a pack with its own fieldCenterM has no half-turn twin")

    def size(key: str) -> Decimal:
        found = re.search(rf"^{key} = ({NUMBER})$", text, re.M)
        if not found:
            raise ValueError(f"the pack must set {key}")
        return Decimal(found.group(1))

    # the first lengthM and widthM are the field's: [field] precedes every shape.
    half = (size("lengthM") / 2, size("widthM") / 2)

    def turn(pair: re.Match) -> str:
        return "[" + ", ".join(_text(h - Decimal(v)) for h, v in zip(half, pair.groups())) + "]"

    out = []
    minimum = None
    for line in text.replace(origin.group(0), f'origin = "{other}"').splitlines(keepends=True):
        key = line.split("=", 1)[0].strip()
        # a half turn exchanges a rectangle's corners, so its old maximum is the new minimum.
        if key == "minM":
            minimum = PAIR.sub(turn, line)
            continue
        if key == "maxM":
            if minimum is None:
                raise ValueError("maxM must follow minM")
            out.append(PAIR.sub(turn, line).replace("maxM", "minM"))
            out.append(minimum.replace("minM", "maxM").rstrip() + ("\n" if line.endswith("\n") else ""))
            minimum = None
            continue
        if minimum is not None:
            raise ValueError("maxM must follow minM")
        if key == "sides" and int(line.split("=", 1)[1]) % 2:
            raise ValueError("a polygon with an odd number of sides changes under a half turn")
        out.append(PAIR.sub(turn, line))
    if minimum is not None:
        raise ValueError("maxM must follow minM")
    result = "".join(out)
    # the editor build turns the committed packs on Python 3.10, and the tests check
    # those same packs on a newer Python.
    if tomllib is not None:
        _check_turned(tomllib.loads(text), tomllib.loads(result), half)
    return result


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    if tomllib is None:
        raise SystemExit("turn_pack.py checks its result with tomllib, which needs Python 3.11 or newer")
    sys.stdout.write(turn_pack(Path(sys.argv[1]).read_text(encoding="utf-8")))
