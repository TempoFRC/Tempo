"""
FFI struct-layout parity pins: every binding lays out each FFI struct the same way.

Check each ctypes Structure's ``ctypes.sizeof(...)`` against the byte count
pinned by C++ ``static_assert`` in ``cpp/include/tempo/detail/Native.h``.
Check field order (``_fields_``, which determines ctypes offsets) against the
Rust ``#[repr(C)]`` structs in ``rust/core/src/ffi.rs``. ctypes has no
compile-time layout check; incorrect layouts can import successfully and
corrupt trajectory inputs.

``CExtraRect`` (32 bytes) and ``CExtraCircle`` (24 bytes) have typed ctypes
twins covered here. Java fills them through raw Pointer offsets in
``java/src/main/java/com/tempo/Replanner.java``.
"""

from __future__ import annotations

import ctypes

import pytest

from tempo._structs import (
    CRobotSpeeds,
    CCrossing,
    CExtraCircle,
    CExtraRect,
    CFollowerGains,
    CPoint2d,
    CPose2d,
    CReplannerConfig,
    CReplanSettings,
    CRobotExtension,
    CRotationKeyframe,
    CTargetState,
    CTrajectoryConstraints,
)

# size pins: ctypes.sizeof(...) vs. the Native.h static_assert byte counts


def test_cpose2d_size_matches_native_header():
    assert ctypes.sizeof(CPose2d) == 24


def test_cpoint2d_size_matches_native_header():
    assert ctypes.sizeof(CPoint2d) == 16


def test_crobotspeeds_size_matches_native_header():
    assert ctypes.sizeof(CRobotSpeeds) == 24


def test_ctrajectoryconstraints_size_matches_native_header():
    assert ctypes.sizeof(CTrajectoryConstraints) == 48


def test_cfollowergains_size_matches_native_header():
    assert ctypes.sizeof(CFollowerGains) == 48


def test_creplansettings_size_matches_native_header():
    assert ctypes.sizeof(CReplanSettings) == 40
    assert CReplanSettings.async_replan.offset == 32
    assert CReplanSettings.mode.offset == 33


def test_crotationkeyframe_size_matches_native_header():
    assert ctypes.sizeof(CRotationKeyframe) == 24


def test_cextrarect_size_matches_native_header():
    assert ctypes.sizeof(CExtraRect) == 32


def test_cextracircle_size_matches_native_header():
    assert ctypes.sizeof(CExtraCircle) == 24


def test_crobotextension_size_matches_native_header():
    assert ctypes.sizeof(CRobotExtension) == 32


def test_ccrossing_size_matches_native_header():
    assert ctypes.sizeof(CCrossing) == 16


def test_ctargetstate_size_matches_native_header():
    assert ctypes.sizeof(CTargetState) == 48








# 64-bit total-size pin: CReplannerConfig
#
# CReplannerConfig holds pointers, so its size is pointer-width-dependent. A
# field-name-order pin alone cannot catch a field-type mistake (e.g. declaring
# ``footprint_vertex_count`` as ``c_uint64`` instead of ``c_uint32`` keeps the
# name list identical while shifting every subsequent field's offset). The
# 432-byte 64-bit count is computed and pinned by the Rust-side layout test
# (rust/core/src/ffi.rs, ``layout_tests``), the single source all four
# languages cite; Native.h and the Java suite carry the same 64-bit pin.


def test_creplannerconfig_size_matches_rust_on_64bit_targets():
    if ctypes.sizeof(ctypes.c_void_p) != 8:
        pytest.skip("CReplannerConfig total-size pin applies to 64-bit targets only")
    assert ctypes.sizeof(CReplannerConfig) == 432


# Field-order pins: _fields_ name order vs. the Rust field order

# the Rust field order for CReplanSettings in rust/core/src/ffi.rs.
_RUST_REPLAN_SETTINGS_FIELD_ORDER = [
    "enabled",
    "tracking_error_threshold_m",
    "min_interval_s",
    "blend_duration_s",
    "async_replan",
    "mode",
]

# the full Rust field order for CReplannerConfig in rust/core/src/ffi.rs,
# verified against the C header
# (cpp/src/Native.h) and Java's own internal FieldOrder list field-for-field.
# this is the single source of truth this test pins Python's ctypes _fields_
# order against: ctypes derives struct offsets from declared field order, so
# a reordering here would silently misalign every field after the swap.
_RUST_REPLANNER_CONFIG_FIELD_ORDER = [
    "pack",
    "alliance",
    "robot_radius_m",
    "footprint_vertices_ptr",
    "footprint_vertex_count",
    "extension",
    "constraints",
    "gains",
    "start_heading_rad",
    "face_travel",
    "rotation_keyframes_ptr",
    "rotation_keyframe_count",
    "end_position",
    "settings",
    "start_pose",
    "start_time_s",
    "avoid_zone_mask",
    "extra_rects_ptr",
    "extra_rect_count",
    "extra_circles_ptr",
    "extra_circle_count",
    "keep_in_rects_ptr",
    "keep_in_rect_count",
    "keep_in_circles_ptr",
    "keep_in_circle_count",
    "cross_order_ptr",
    "cross_order_count",
    "terrain_cross_speed_ptr",
    "terrain_cross_speed_count",
    "follower_kind",
    "lookahead_m",
    "track_m",
    "curve_mode",
    "max_angular_velocity_rad_s",
    "follower_latency_s",
]


def _field_names(struct_cls: type[ctypes.Structure]) -> list[str]:
    return [name for name, _ in struct_cls._fields_]


def test_creplansettings_field_order_matches_rust():
    assert _field_names(CReplanSettings) == _RUST_REPLAN_SETTINGS_FIELD_ORDER


def test_creplannerconfig_field_order_matches_rust():
    assert _field_names(CReplannerConfig) == _RUST_REPLANNER_CONFIG_FIELD_ORDER
