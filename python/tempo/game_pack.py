from __future__ import annotations
import ctypes
from enum import Enum
from pathlib import Path
from typing import Optional, Tuple, TYPE_CHECKING

from ._native import _lib, last_error
from ._structs import CPoint2d
from .types import TempoException
from ._geometry import _Point, as_point, out_point

if TYPE_CHECKING:
    from wpimath.geometry import Translation2d  # type: ignore[import]

    from .alliance import Alliance


class ElementKind(Enum):
    """the four buckets a game pack declares elements in.

    the buckets behave differently: only ``REGION`` answers zone containment,
    only ``TERRAIN`` is crossable, only ``AVOID_ZONE`` is maskable. See
    :meth:`GamePack.element_kind`.
    """

    OBSTACLE = "an [[obstacles]] entry"
    TERRAIN = "a [[terrain]] entry"
    REGION = "a [[regions]] entry"
    AVOID_ZONE = 'a [[regions]] entry with effect = "avoid"'

    @property
    def toml_table(self) -> str:
        """the TOML entry this bucket is declared as, with its article, for an
        error to name."""
        return self.value


_ELEMENT_KINDS = {
    1: ElementKind.OBSTACLE,
    2: ElementKind.TERRAIN,
    3: ElementKind.REGION,
    4: ElementKind.AVOID_ZONE,
}

#: Most TOML this loader will hand to the parser, in bytes.
#:
#: a game pack is hand-authored and read off the robot's deploy directory, so
#: its size is outside the library's control. The core decodes the document
#: into its geometry. A pack in the plain form peaks near 10x the input in
#: live allocations, and one outside it, which the core hands to its general
#: TOML parser, near 50x: measured on x86, a 4 MB pack of that kind peaks near
#: 190 MB and a 12 MB pack near 550 MB. A roboRIO 2 has 512 MB and a roboRIO 1
#: has 256 MB, so a pack in the high single-digit megabytes exhausts memory
#: mid-match rather than failing to load.
#:
#: 4 MB is about 400x the largest pack this project ships (10.8 KB), which puts
#: the limit above any hand-authored pack while still catching a truncated
#: download, the wrong file, and a generator stuck in a loop. The same number is
#: enforced in the Java and C++ wrappers.
MAX_PACK_BYTES = 4 * 1024 * 1024


def _refuse_oversize(what: str, size: int) -> None:
    """Raise if ``size`` is over the limit. One wording for every entry point.

    the message names the limit rather than the file's own size: callers stop
    reading one byte past the limit, so the true size is unknown here.
    """
    if size <= MAX_PACK_BYTES:
        return
    raise TempoException(
        f"[Tempo] refused to load game pack from {what}: it is larger than the "
        f"{MAX_PACK_BYTES}-byte limit. Real packs are a few kilobytes; parsing "
        f"allocates roughly 50x the file size, so a pack this large would "
        f"exhaust the robot's memory instead of loading. Check that this is a "
        f"game pack and not a truncated download or the wrong file."
    )


class GamePack:
    """
    a loaded game pack. Thin wrapper around the native pack handle.

    Loaded once at robot init and typically kept alive for the full match.
    multiple Replanners share the same GamePack via Rust's Arc, the pack
    stays alive as long as any Replanner is using it, even after close().

    use as a context manager or call close() explicitly:
        with GamePack.load(path) as pack:
            ...

    a close while a route build reads the pack takes effect when that build
    ends.
    """

    @classmethod
    def bundled(cls, pack):
        """Load a registered enum or id from this artifact's bundled resources.

        the pack measures from the same origin as the installed RobotPy's poses:
        the field center from WPILib 2027 beta 1 on, and the blue corner before it.
        """
        from ._wpilib_version import bundled_pack_toml
        from .game_packs import GamePacks
        selected = pack if isinstance(pack, GamePacks) else GamePacks.from_id(pack)
        data = bundled_pack_toml(selected.id)
        _refuse_oversize(selected.id, len(data))
        return cls.from_toml(data.decode("utf-8"))

    def __init__(self, handle: int, source_path: Optional[Path],
                 toml: Optional[bytes] = None) -> None:
        self._handle: int = handle
        # set by close(), including one a route build holding the pack defers
        self._close_requested = False
        self._source_path = source_path
        # the TOML the pack was loaded from
        self._toml = toml
        self._field_center: Optional[_Point] = None
        self._default_avoid_mask: Optional[int] = None
        self._is_rotationally_symmetric: Optional[bool] = None

    @classmethod
    def load(cls, path: Path) -> "GamePack":
        """load a game pack from a TOML file on disk."""
        # bounded read: one byte past the limit is enough to know the file is
        # over it, and nothing larger is ever allocated. A stat() size is not
        # usable in its place, since a path that is not a regular file can
        # report zero and still stream without end.
        with open(path, "rb") as handle_in:
            data = handle_in.read(MAX_PACK_BYTES + 1)
        _refuse_oversize(str(path), len(data))
        handle = _lib.tempo_load_pack(data, len(data))
        if not handle:
            raise TempoException(
                f"[Tempo] failed to load game pack from {path}: {last_error()}")
        return cls(handle, path, data)

    @classmethod
    def from_toml(cls, toml: str) -> "GamePack":
        """Parse a pack from TOML text, bypassing startup pack discovery."""
        data = toml.encode("utf-8")
        _refuse_oversize("the supplied TOML", len(data))
        handle = _lib.tempo_load_pack(data, len(data))
        if not handle:
            raise TempoException(
                f"[Tempo] failed to load game pack from the supplied TOML: {last_error()}")
        return cls(handle, None, data)

    @property
    def source_path(self) -> Optional[Path]:
        return self._source_path

    def _same_content(self, other: "GamePack") -> bool:
        """whether ``other`` is open and was loaded from the same TOML as this
        pack, byte for byte: a config applied again loads the pack it loaded
        before, and Tempo keeps the one it has."""
        return (bool(self._handle) and bool(other._handle)
                and self._toml is not None and self._toml == other._toml)

    def symmetry_code(self) -> int:
        """declared field symmetry (C5): 0 rotational, 1 mirror, 2 none.

        the wrappers dispatch the alliance flip on this so a mirror-symmetric
        pack's runtime mirror lands on the derived red geometry.
        """
        cached = getattr(self, "_symmetry_code", None)
        if cached is None:
            cached = int(_lib.tempo_pack_symmetry(self.handle()))
            self._symmetry_code = cached
        return cached

    def field_center(self) -> "Translation2d":
        """the mirroring pivot used by the centerRotate alliance transform."""
        return out_point(self._center())

    def _center(self) -> _Point:
        """:meth:`field_center` as the private point the mirroring math reads."""
        if self._field_center is None:
            buf = (ctypes.c_double * 2)()
            ok = _lib.tempo_pack_field_center(self.handle(), buf)
            if not ok:
                raise TempoException(f"tempo_pack_field_center failed: {last_error()}")
            self._field_center = _Point(buf[0], buf[1])
        return self._field_center

    def is_rotationally_symmetric(self) -> bool:
        """True if this pack declares ``[field] origin = "fieldCenter"``, the
        rotationally symmetric frame whose origin is the middle of the field.
        False for ``alwaysBlue``, whose origin is the blue-alliance corner."""
        if self._is_rotationally_symmetric is None:
            self._is_rotationally_symmetric = bool(
                _lib.tempo_pack_is_field_center(self.handle())
            )
        return self._is_rotationally_symmetric

    def avoid_zone_count(self) -> int:
        return _lib.tempo_pack_avoid_zone_count(self.handle())

    def avoid_zone_id(self, index: int) -> Optional[str]:
        """Id of the avoid zone at ``index`` (the avoid-mask bit position), or
        ``None`` when ``index`` is out of range."""
        buf = ctypes.create_string_buffer(64)
        length = _lib.tempo_pack_avoid_zone_id(self.handle(), index, buf, len(buf))
        if length == 0:
            return None
        if length > len(buf):
            buf = ctypes.create_string_buffer(length)
            length = _lib.tempo_pack_avoid_zone_id(self.handle(), index, buf, len(buf))
        return buf.raw[:length].decode("utf-8")

    def _avoid_zone_mask(self, id_str: str) -> int:
        """internal: avoid-mask bits of every avoid zone with the given ID (the
        authored zone and, on a symmetric pack, its derived copy on the other
        alliance half), or 0 if not found."""
        encoded = id_str.encode("utf-8")
        return _lib.tempo_pack_avoid_zone_mask(self.handle(), encoded, len(encoded))

    def _terrain_index(self, id_str: str) -> int:
        """internal: bit index of the terrain with the given id, or -1 if not found."""
        encoded = id_str.encode("utf-8")
        return _lib.tempo_pack_terrain_index_by_id(self.handle(), encoded, len(encoded))

    def _default_avoid_mask_value(self) -> int:
        """internal: bitmask: bit i set means avoid zone i is enabled by default."""
        if self._default_avoid_mask is None:
            self._default_avoid_mask = _lib.tempo_pack_default_avoid_mask(self.handle())
        return self._default_avoid_mask

    def _element_bounds(self, id_str: str) -> Optional[Tuple[float, float, float, float]]:
        """Axis-aligned bounding box (min_x, min_y, max_x, max_y) of a named
        element (obstacle, zone, or avoid zone), or None if the id is unknown.
        used to resolve `stay_within` named regions."""
        encoded = id_str.encode("utf-8")
        out = (ctypes.c_double * 4)()
        ok = _lib.tempo_pack_element_bounds(self.handle(), encoded, len(encoded), out)
        if not ok:
            return None
        return (out[0], out[1], out[2], out[3])

    def has_element(self, id_str: str) -> bool:
        """whether ``id_str`` names an obstacle, region, avoid zone, or terrain.

        covers all four buckets, so it can validate the ids a route names.
        :meth:`point_in_zone` only sees ``[[regions]]``: it returns False for a
        valid obstacle or terrain id, and cannot tell "unknown" from "valid,
        different bucket".
        """
        return self.element_kind(id_str) is not None

    def element_kind(self, id_str: str) -> Optional[ElementKind]:
        """which of the pack's four buckets ``id_str`` lives in, or None.

        the buckets behave differently: only ``REGION`` answers
        :meth:`point_in_zone`, only ``TERRAIN`` can be crossed, only
        ``AVOID_ZONE`` can be masked off. Authoring checks use this bucket to
        reject invalid operations, such as ``Condition.entered("hub")`` when
        ``hub`` is an ``[[obstacles]]`` entry.
        """
        encoded = id_str.encode("utf-8")
        code = _lib.tempo_pack_element_kind(self.handle(), encoded, len(encoded))
        return _ELEMENT_KINDS.get(int(code))

    def field_length_m(self) -> float:
        """Field length (+X direction), meters."""
        return self._field_dimensions()[0]

    def field_width_m(self) -> float:
        """Field width (+Y direction), meters."""
        return self._field_dimensions()[1]

    def _field_dimensions(self) -> Tuple[float, float]:
        buf = (ctypes.c_double * 2)()
        ok = _lib.tempo_pack_field_dimensions(self.handle(), buf)
        if not ok:
            raise TempoException(f"tempo_pack_field_dimensions failed: {last_error()}")
        return (buf[0], buf[1])

    def point_in_obstacle(self, point: "Translation2d", alliance: "Alliance") -> bool:
        """whether ``point`` (a wpimath ``Translation2d`` or an ``(x, y)`` pair)
        is inside any obstacle active for ``alliance``."""
        point = as_point(point)
        p = CPoint2d(x_m=point.x_m, y_m=point.y_m)
        return bool(_lib.tempo_pack_point_in_obstacle(self.handle(), p, alliance.code))

    def point_in_zone(self, point: "Translation2d", zone_id: str) -> bool:
        """whether ``point`` (a wpimath ``Translation2d`` or an ``(x, y)`` pair)
        is inside the named zone (False if the id is unknown)."""
        point = as_point(point)
        p = CPoint2d(x_m=point.x_m, y_m=point.y_m)
        encoded = zone_id.encode("utf-8")
        return bool(_lib.tempo_pack_point_in_zone(self.handle(), p, encoded, len(encoded)))

    def handle(self) -> int:
        if not self._handle:
            raise TempoException("GamePack has been closed")
        return self._handle

    def close(self) -> None:
        """release the native pack. A route build that holds this pack keeps it
        open until the build lets it go, since its helper thread can be inside
        a native call on it; that build closes it then. A second call does
        nothing."""
        from . import _build_inputs
        self._close_requested = True
        handle = _build_inputs.closing(self)
        if handle:
            _lib.tempo_free_pack(handle)

    def _take_handle(self) -> int:
        """the native handle, leaving this pack closed; 0 once closed."""
        handle, self._handle = self._handle, 0
        return handle

    def __enter__(self) -> "GamePack":
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def __del__(self) -> None:
        # a build holds a reference to the pack it reads, so an unreferenced
        # pack is held by none, and the build lock is not taken here: a
        # collection can run this on a thread that already holds it.
        handle = self._take_handle()
        if handle:
            _lib.tempo_free_pack(handle)
