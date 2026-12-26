"""the WPILib version check, run as Tempo is configured.

The parse and compare rules are Java's ``WpilibVersionGuard`` and C++'s
``WpilibVersion.h``, pinned by ``tests/fixtures/api/wpilibVersionGuard.json``.

One robotpy-tempo release serves every WPILib year in :data:`SUPPORTED_YEARS`:
its adapter resolves RobotPy's names at runtime (``_wpi_compat``) and the
native library does not depend on the year. The check refuses a RobotPy of any
other year, whose API Tempo was not built for, and notes a 2027 pre-release
that the adapter has not been checked against. A name the adapter cannot
resolve on such a release raises an error naming it.

``import tempo`` runs the check, reading RobotPy's version from its package
metadata without importing it, and prints what it finds. The entries that reach
WPILib (``Tempo.configure``, ``Setlist.configure``, importing
``tempo.wpi``, public ``Replanner`` geometry calls, and RobotPy lookups in
``_geometry`` and ``_wpi_compat``) call :func:`require`, which raises the refusal.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, NamedTuple, Optional

from .types import TempoException

#: the minor version WPILib's build gives a local, untagged build.
LOCAL_MINOR = 424242
# 2027.424242.0.0: a local WPILib build, with anything after it.
_LOCAL = re.compile(r"(\d{4})\.424242\.(\d+)(?:\.\d+)?(?:[-+.].*)?")
# 2027.0.0-alpha-7, then an optional git-describe suffix and -dirty.
_WPILIB = re.compile(
    r"(\d{4})\.(\d+)\.(\d+)(?:-(alpha|beta|rc)-(\d+))?(-\d+-g[0-9a-f]+)?(-dirty)?")
# 2027.1-1.0-beta: year.image-major.minor and the stage, then the same suffixes.
_IMAGE = re.compile(
    r"(\d{4})\.([1-9]\d*)-([1-9]\d*)\.(\d+)(?:-(alpha|beta|rc))?(-\d+-g[0-9a-f]+)?(-dirty)?")
# RobotPy's PEP 440 spelling: 2027.0.0a7, 2027.0.0a6.post1, 2026.2.1.1.
_ROBOTPY = re.compile(r"(\d{4})\.(\d+)\.(\d+)(?:(a|b|rc)(\d+)|\.\d+)?(?:\.post\d+)?")
_PRE_KINDS = {"a": "alpha", "b": "beta", "rc": "rc"}

#: the WPILib years whose RobotPy robotpy-tempo runs on. python/pyproject.toml's
#: ``robotpy`` requirement spans the same years.
SUPPORTED_YEARS = (2026, 2027)

#: the RobotPy 2027 pre-releases ``_wpi_compat`` was checked against. RobotPy numbers
#: WPILib 2027.1-1.0-beta 2027.1.0b1, leaving out the SystemCore image version.
CHECKED_2027 = ("2027.0.0a6", "2027.0.0a7", "2027.0.0a8", "2027.1.0b1")


@dataclass(frozen=True)
class Version:
    """a parsed version: the release it names and whether the text names
    commits after that release. ``image`` is the SystemCore image version of a
    ``2027.1-1.0-beta`` spelling, whose major and minor versions are ``minor`` and
    ``patch``, and 0 for every other spelling."""
    year: int
    minor: int
    patch: int
    pre_kind: Optional[str]
    pre_number: int
    dev_build: bool
    image: int = 0

    def release(self) -> str:
        """the release in WPILib's spelling, e.g. ``2027.0.0-alpha-7``."""
        if self.image:
            base = f"{self.year}.{self.image}-{self.minor}.{self.patch}"
            return base if self.pre_kind is None else f"{base}-{self.pre_kind}"
        base = f"{self.year}.{self.minor}.{self.patch}"
        return base if self.pre_kind is None else f"{base}-{self.pre_kind}-{self.pre_number}"

    def local_build(self) -> bool:
        """whether this is a local WPILib build, which names no release."""
        return self.minor == LOCAL_MINOR

    def runs_on(self, running: "Version") -> bool:
        """whether an artifact built for this version runs on ``running``."""
        if (self.year, self.image) != (running.year, running.image):
            return False
        if self.image:
            return self.minor == running.minor and running.patch >= self.patch
        if self.pre_kind is None and running.pre_kind is None:
            return (running.minor, running.patch) >= (self.minor, self.patch)
        return (self.minor, self.patch, self.pre_kind, self.pre_number) == (
            running.minor, running.patch, running.pre_kind, running.pre_number)


class Line(NamedTuple):
    """a WPILib version a Tempo artifact exists for, and the vendordep installing it."""
    version: str
    vendordep: str


class Verdict(NamedTuple):
    """``kind`` is match, note, mismatch or unreadable; ``message`` is None for match."""
    kind: str
    message: Optional[str]


def parse(text: str) -> Optional[Version]:
    """the version ``text`` names, or None when it is not a version."""
    m = _LOCAL.fullmatch(text)
    if m:
        return Version(int(m[1]), LOCAL_MINOR, int(m[2]), None, 0, True)
    m = _IMAGE.fullmatch(text)
    if m:
        return Version(int(m[1]), int(m[3]), int(m[4]), m[5], 0, bool(m[6] or m[7]),
                       image=int(m[2]))
    m = _WPILIB.fullmatch(text)
    if m:
        return Version(int(m[1]), int(m[2]), int(m[3]), m[4],
                       int(m[5]) if m[5] else 0, bool(m[6] or m[7]))
    m = _ROBOTPY.fullmatch(text)
    if m:
        return Version(int(m[1]), int(m[2]), int(m[3]),
                       _PRE_KINDS[m[4]] if m[4] else None, int(m[5]) if m[5] else 0, False)
    return None


def _join_and(items: List[str]) -> str:
    if len(items) <= 1:
        return items[0] if items else ""
    return ", ".join(items[:-1]) + " and " + items[-1]


def compare(built: str, running: str, supported: List[Line]) -> Verdict:
    """check an artifact built for ``built`` against a robot running ``running``,
    naming the fix from ``supported``."""
    target, actual = parse(built), parse(running)
    if target is None or actual is None:
        return Verdict("unreadable", f"[Tempo] Cannot read the robot's WPILib version "
                       f"\"{running}\"; this Tempo build targets WPILib {built}. "
                       f"Tempo runs without the version check.")
    if actual.local_build() and actual.year == target.year:
        return Verdict("note", f"[Tempo] The robot runs WPILib {running}, a local development "
                       f"build of WPILib {actual.year}; Tempo cannot tell which release it "
                       f"follows and runs without checking it against {built}.")
    if target.runs_on(actual):
        if not actual.dev_build:
            return Verdict("match", None)
        return Verdict("note", f"[Tempo] The robot runs WPILib {running}, a development "
                       f"build after {actual.release()}; Tempo checks it as {actual.release()}.")
    message = (f"[Tempo] This Tempo build targets WPILib {built}; "
               f"the robot runs WPILib {running}. ")
    fit = next((line for line in supported
                if (candidate := parse(line.version)) is not None
                and candidate.runs_on(actual)), None)
    if fit is not None:
        message += (f"Install Tempo's vendordep for WPILib {fit.version} ({fit.vendordep}) "
                    f"in place of this one, or install WPILib {built}.")
    else:
        shown = running if actual.local_build() else actual.release()
        message += (f"No Tempo build supports WPILib {shown}. Tempo has builds "
                    f"for WPILib {_join_and([line.version for line in supported])}; move the "
                    f"robot project to one of those and install its Tempo vendordep.")
    return Verdict("mismatch", message + " Tempo does not run until the two match.")


def _years(years, last: str = "and") -> str:
    shown = [str(year) for year in years]
    return shown[0] if len(shown) == 1 else ", ".join(shown[:-1]) + f" {last} " + shown[-1]


def check_robotpy(running: str, supported=SUPPORTED_YEARS) -> Verdict:
    """check RobotPy's wpilib ``running`` against the WPILib years in ``supported``."""
    actual = parse(running)
    if actual is None:
        return Verdict("unreadable", f"[Tempo] Cannot read RobotPy's WPILib version "
                       f"\"{running}\"; robotpy-tempo runs on RobotPy {_years(supported)}. "
                       f"Tempo runs without the version check.")
    if actual.year not in supported:
        return Verdict("mismatch", f"[Tempo] This robotpy-tempo runs on RobotPy "
                       f"{_years(supported)}; the robot runs RobotPy {running}. "
                       f"Move the robot project to RobotPy "
                       f"{_years(supported, 'or')}, or install a robotpy-tempo release for "
                       f"WPILib {actual.year}. Tempo does not run on this RobotPy.")
    checked = {known.release() for known in map(parse, CHECKED_2027) if known is not None}
    if actual.pre_kind is not None and actual.release() not in checked:
        return Verdict("note", f"[Tempo] This robotpy-tempo was checked against "
                       f"RobotPy {_join_and(list(CHECKED_2027))}; the robot runs RobotPy "
                       f"{running}. Tempo looks up RobotPy's "
                       f"names at runtime and reports any it cannot find.")
    return Verdict("match", None)


_refusal: Optional[str] = None
_checked = False


def _robotpy_version() -> Optional[str]:
    """RobotPy's wpilib version from its package metadata, or None without RobotPy."""
    try:
        from importlib.metadata import PackageNotFoundError, version
        return version("wpilib")
    except PackageNotFoundError:
        pass
    except Exception:
        return None
    import sys
    module = sys.modules.get("wpilib")
    found = getattr(module, "__version__", None)
    return found if isinstance(found, str) else None


# PEP 440's development and local parts, which name a build of the release before them.
_BUILD_SUFFIX = re.compile(r"(?:\.dev\d+)?(?:\+[A-Za-z0-9.]+)?")


def _running_release() -> Optional[Version]:
    """the release the installed RobotPy builds, or None without RobotPy or when its
    version names none. A development or local build such as ``2026.2.2.dev1`` or
    ``2027.0.0a8+team.1`` is its release here, though :func:`parse` does not read it:
    a robot that runs unchecked still needs that release's field frame."""
    running = _robotpy_version()
    if running is None:
        return None
    parsed = parse(running)
    if parsed is None:
        cut = re.search(r"\.dev\d|\+", running)
        if cut is not None and _BUILD_SUFFIX.fullmatch(running, cut.start()):
            parsed = parse(running[:cut.start()])
    return parsed


def running_year() -> Optional[int]:
    """the WPILib year of the installed RobotPy, or None without RobotPy or when its
    version names no release."""
    parsed = _running_release()
    return parsed.year if parsed is not None else None


def poses_from_field_center() -> bool:
    """whether the installed RobotPy measures poses from the field center with +X
    toward blue, as WPILib does from 2027 beta 1 on. 2026 and the 2027 alphas measure
    from the blue corner. Without RobotPy, or when its version names no release, the
    answer is the newest WPILib's."""
    parsed = _running_release()
    if parsed is None:
        return True
    if parsed.year != 2027:
        return parsed.year > 2027
    return not (parsed.pre_kind == "alpha" and parsed.image == 0)


def bundled_pack_toml(pack_id: str) -> bytes:
    """a bundled game pack, in the field frame of the installed RobotPy's poses."""
    from importlib.resources import files
    packs = files("tempo") / "packs"
    if poses_from_field_center():
        packs = packs / "center"
    return (packs / f"{pack_id}.toml").read_bytes()


def check() -> Optional[str]:
    """run the check on the first call, printing and reporting what it finds, and
    return the refusal, or None when Tempo may run. Never raises."""
    global _refusal, _checked
    if _checked:
        return _refusal
    _checked = True
    running = _robotpy_version()
    if running is None:
        return None
    verdict = check_robotpy(running, SUPPORTED_YEARS)
    if verdict.message is not None:
        print(verdict.message, flush=True)
    if verdict.kind == "mismatch":
        _report(verdict.message)
        _refusal = verdict.message
    return _refusal


def _report(message: str) -> None:
    """the Driver Station's error tab, when RobotPy is already loaded; stdout has it
    either way. Importing RobotPy here would make ``import tempo`` load it."""
    import sys
    wpilib = sys.modules.get("wpilib")
    if wpilib is None:
        return
    try:
        from . import _wpi_compat
        reporter = _wpi_compat.resolve(wpilib, *_wpi_compat._REPORT_ERROR)
        if reporter is not None:
            reporter(message, False)
    except Exception:
        # no HAL off a robot; stdout already has it.
        pass


def require() -> None:
    """run the check once and refuse every later call after a mismatch.

    Raises :class:`TempoException` naming the RobotPy and the fix when the
    robot runs a RobotPy of a year outside :data:`SUPPORTED_YEARS`. Nothing happens without RobotPy.
    """
    refused = _refusal if _checked else check()
    if refused is not None:
        raise TempoException(refused)


def passed() -> bool:
    """whether the check has run and let Tempo run: :func:`require` then does
    nothing until the check is reset."""
    return _checked and _refusal is None


def _reset_for_testing() -> None:
    global _refusal, _checked
    _refusal = None
    _checked = False
