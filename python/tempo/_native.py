"""
ctypes bindings for libtempo_core. Single point of contact between Python and Rust.

usage: every other module imports from here; no one calls ctypes directly.

library search order:
  1. Same directory as this file (a platform wheel's library)
  2. native/roborio/ beside this file, on a roboRIO only (the py3-none-any
     wheel's library; off a roboRIO that wheel has no library to load)
  3. ../native/ (explicit override)
  4. Rust build output: release, debug, roboRIO/Systemcore cross-compile

the search stops at step 4 and never falls through to the ambient system library
path: ctypes.util.find_library on Linux runs whatever `gcc` is first on PATH,
which turns `import tempo` into a subprocess spawn. Past step 4 there is no copy
of the library Tempo put anywhere, so the load fails with the message built by
_search_failure_message.
"""

from __future__ import annotations
import ctypes
import os
import platform
import sys
from pathlib import Path

from ._structs import (
    CPose2d,
    CPoint2d,
    CRobotSpeeds,
    CReplannerConfig,
    CCrossingTarget,
    CTargetState,
)


def _search_failure_message(lib_name: str, searched: "list[Path]") -> str:
    """the full story for a failed native load: every path tried, plus what a
    missing library means on a robot (deploy shipped without the robot-native
    build) vs a dev box (Rust not built)."""
    return "\n".join([
        f"Cannot find {lib_name}.",
        "",
        "Searched:",
        *[f"  - {p}" for p in searched],
        "",
        "On a robot: the native library must sit next to tempo/_native.py - a",
        "missing file there means the deploy shipped WITHOUT the matching",
        "roboRIO or Systemcore build of tempo_core; rebuild/redeploy with the",
        "robot native included.",
        "On a dev machine: build it with  cd rust && cargo build --release",
    ])


# the roboRIO library in the py3-none-any wheel. PyPI takes no linux_roborio
# wheel, so the roboRIO installs the platform-independent wheel, which every
# platform without a wheel of its own falls back to as well.
_ROBORIO_DIR = Path(__file__).parent / "native" / "roborio"


def _on_roborio() -> bool:
    """whether this is a roboRIO: an ARMv7 NI Linux Real-Time image, found by the
    file RobotPy's own roboRIO check looks for (wpilib/_impl/start.py)."""
    return (platform.machine() == "armv7l"
            and os.path.exists("/etc/natinst/share/scs_imagemetadata.ini"))


def _no_build_message() -> str:
    return "\n".join([
        f"robotpy-tempo has no native library for this computer ({sys.platform}, "
        f"{platform.machine()}).",
        "",
        "pip installed the platform-independent robotpy-tempo wheel, which carries only",
        "the roboRIO library. Tempo runs on Windows x86-64, Linux x86-64 and AArch64",
        "with glibc 2.34 or newer, the roboRIO and SystemCore. There is no macOS",
        "wheel yet.",
    ])


def _load_library() -> ctypes.CDLL:
    lib_name = {
        "linux":  "libtempo_core.so",
        "darwin": "libtempo_core.dylib",
        "win32":  "tempo_core.dll",
    }.get(sys.platform, "libtempo_core.so")

    here = Path(__file__).parent
    roborio = _ROBORIO_DIR / "libtempo_core.so"
    if roborio.exists() and not (here / lib_name).exists():
        if not _on_roborio():
            raise OSError(_no_build_message())
        return ctypes.CDLL(str(roborio))

    candidate_dirs = [
        here,
        here.parent / "native",
    ]
    rust_target = Path(__file__).parent.parent.parent / "rust" / "target"
    candidate_dirs += [
        rust_target / "release",
        rust_target / "debug",
        # the actual cross target (see rust/.cargo/config.toml): soft-float
        # gnueabi, matching the FRC GCC's default ABI.
        rust_target / "arm-unknown-linux-gnueabi" / "release",
        # WPILib 2027 Systemcore: 64-bit ARM Linux.
        rust_target / "aarch64-unknown-linux-gnu" / "release",
    ]

    for d in candidate_dirs:
        candidate = d / lib_name
        if candidate.exists():
            return ctypes.CDLL(str(candidate))

    raise OSError(_search_failure_message(lib_name, candidate_dirs))


_lib: ctypes.CDLL = _load_library()

# error retrieval
_lib.tempo_last_error.restype  = ctypes.c_char_p
_lib.tempo_last_error.argtypes = []

_lib.tempo_authoring_query_v1.restype = ctypes.c_void_p
_lib.tempo_authoring_query_v1.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]
_lib.tempo_authoring_free_v1.restype = None
_lib.tempo_authoring_free_v1.argtypes = [ctypes.c_void_p]


def authoring_query(request, pack=None):
    """Copy a core-owned UTF-8 result before releasing its allocation."""
    import json

    encoded = json.dumps(request, allow_nan=False).encode("utf-8")
    if len(encoded) > 0xFFFFFFFF:
        raise ValueError("authoring query exceeds u32")
    answer = _lib.tempo_authoring_query_v1(pack, encoded, len(encoded))
    if not answer:
        message = _lib.tempo_last_error()
        raise RuntimeError(message.decode("utf-8") if message else "core authoring query failed")
    try:
        return json.loads(ctypes.string_at(answer))
    finally:
        _lib.tempo_authoring_free_v1(answer)

# game pack lifecycle
_lib.tempo_load_pack.restype  = ctypes.c_void_p
_lib.tempo_load_pack.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
# argtypes[1] is c_uint32, which is 32 bits on every target. c_ulong / c_size_t
# are 8 bytes on a 64-bit dev box and 4 bytes on the 32-bit roboRIO, so either
# would disagree with the u32 length the Rust side reads.

_lib.tempo_free_pack.restype  = None
_lib.tempo_free_pack.argtypes = [ctypes.c_void_p]

_lib.tempo_pack_field_center.restype  = ctypes.c_uint8
_lib.tempo_pack_field_center.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_double),  # double[2] out buffer
]

_lib.tempo_pack_is_field_center.restype  = ctypes.c_uint8
_lib.tempo_pack_is_field_center.argtypes = [ctypes.c_void_p]
_lib.tempo_pack_symmetry.restype  = ctypes.c_uint8
_lib.tempo_pack_symmetry.argtypes = [ctypes.c_void_p]

_lib.tempo_pack_avoid_zone_count.restype  = ctypes.c_uint32
_lib.tempo_pack_avoid_zone_count.argtypes = [ctypes.c_void_p]

_lib.tempo_pack_avoid_zone_mask.restype  = ctypes.c_uint64
_lib.tempo_pack_avoid_zone_mask.argtypes = [
    ctypes.c_void_p,
    ctypes.c_char_p,    # UTF-8 id bytes
    ctypes.c_uint32,    # id byte length (u32, not c_size_t)
]

_lib.tempo_pack_avoid_zone_id.restype  = ctypes.c_uint32
_lib.tempo_pack_avoid_zone_id.argtypes = [
    ctypes.c_void_p,
    ctypes.c_uint32,            # zone index (avoid-mask bit position)
    ctypes.c_char_p,            # out buffer for the UTF-8 id
    ctypes.c_uint32,            # out buffer capacity
]

_lib.tempo_pack_terrain_count.restype  = ctypes.c_uint32
_lib.tempo_pack_terrain_count.argtypes = [ctypes.c_void_p]

_lib.tempo_pack_terrain_index_by_id.restype  = ctypes.c_int32
_lib.tempo_pack_terrain_index_by_id.argtypes = [
    ctypes.c_void_p,
    ctypes.c_char_p,
    ctypes.c_uint32,
]

_lib.tempo_pack_default_avoid_mask.restype  = ctypes.c_uint64
_lib.tempo_pack_default_avoid_mask.argtypes = [ctypes.c_void_p]

_lib.tempo_pack_element_bounds.restype  = ctypes.c_uint8
_lib.tempo_pack_element_bounds.argtypes = [
    ctypes.c_void_p,
    ctypes.c_char_p,                  # UTF-8 id bytes
    ctypes.c_uint32,                  # id byte length (u32)
    ctypes.POINTER(ctypes.c_double),  # double[4] out: minX, minY, maxX, maxY
]

_lib.tempo_pack_element_kind.restype  = ctypes.c_uint8
_lib.tempo_pack_element_kind.argtypes = [
    ctypes.c_void_p,
    ctypes.c_char_p,                  # UTF-8 id bytes
    ctypes.c_uint32,                  # id byte length (u32)
]

# pack spatial queries
_lib.tempo_pack_field_dimensions.restype  = ctypes.c_uint8
_lib.tempo_pack_field_dimensions.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_double),  # double[2] out: length, width
]

_lib.tempo_pack_point_in_obstacle.restype  = ctypes.c_uint8
_lib.tempo_pack_point_in_obstacle.argtypes = [
    ctypes.c_void_p,
    CPoint2d,         # by value
    ctypes.c_uint8,   # alliance (0=Blue,1=Red,2=Neutral)
]

_lib.tempo_pack_point_in_zone.restype  = ctypes.c_uint8
_lib.tempo_pack_point_in_zone.argtypes = [
    ctypes.c_void_p,
    CPoint2d,         # by value
    ctypes.c_char_p,  # UTF-8 zone id
    ctypes.c_uint32,  # id byte length
]

# replanner lifecycle
_lib.tempo_replanner_new.restype  = ctypes.c_void_p
_lib.tempo_replanner_new.argtypes = [ctypes.POINTER(CReplannerConfig)]

_lib.tempo_replanner_new_via.restype  = ctypes.c_void_p
_lib.tempo_replanner_new_via.argtypes = [
    ctypes.POINTER(CReplannerConfig),
    ctypes.POINTER(CPoint2d),  # vias array
    ctypes.c_uint32,           # via_count
]

_lib.tempo_replanner_new_via_capped.restype  = ctypes.c_void_p
_lib.tempo_replanner_new_via_capped.argtypes = [
    ctypes.POINTER(CReplannerConfig),
    ctypes.POINTER(CPoint2d),   # vias array
    ctypes.POINTER(ctypes.c_double),  # per-via speed caps (m/s), parallel to vias
    ctypes.c_uint32,            # via_count
]

_lib.tempo_replanner_new_targeted.restype = ctypes.c_void_p
_lib.tempo_replanner_new_targeted.argtypes = [
    ctypes.POINTER(CReplannerConfig),
    ctypes.POINTER(CPoint2d),
    ctypes.POINTER(ctypes.c_double),
    ctypes.c_uint32,
    ctypes.POINTER(CCrossingTarget),
    ctypes.c_uint32,
]

_lib.tempo_replanner_new_with_angular_acceleration.restype = ctypes.c_void_p
_lib.tempo_replanner_new_with_angular_acceleration.argtypes = [
    ctypes.POINTER(CReplannerConfig),
    ctypes.POINTER(CPoint2d),
    ctypes.POINTER(ctypes.c_double),
    ctypes.c_uint32,
    ctypes.POINTER(CCrossingTarget),
    ctypes.c_uint32,
    ctypes.c_double,
]

_lib.tempo_replanner_new_with_margin_v1.restype = ctypes.c_void_p
_lib.tempo_replanner_new_with_margin_v1.argtypes = [
    *_lib.tempo_replanner_new_with_angular_acceleration.argtypes,
    ctypes.c_double,
]

# the mecanum twin: strafe efficiency, turn radius (NaN takes it from the
# footprint) and a u8 free-heading flag, nonzero when the host picks the
# heading while driving.
_lib.tempo_replanner_new_mecanum_v2.restype = ctypes.c_void_p
_lib.tempo_replanner_new_mecanum_v2.argtypes = [
    *_lib.tempo_replanner_new_with_margin_v1.argtypes,
    ctypes.c_double,
    ctypes.c_double,
    ctypes.c_uint8,
    ctypes.c_double,
    ctypes.POINTER(ctypes.c_double),
    ctypes.c_uint32,
]

_lib.tempo_replanner_vias_passed.restype  = ctypes.c_uint32
_lib.tempo_replanner_vias_passed.argtypes = [
    ctypes.c_void_p,  # replanner handle
    ctypes.c_double,  # now_s
]

_lib.tempo_replanner_free.restype  = None
_lib.tempo_replanner_free.argtypes = [ctypes.c_void_p]

# replanner hot path
_lib.tempo_replanner_tick.restype  = CRobotSpeeds
_lib.tempo_replanner_tick.argtypes = [
    ctypes.c_void_p,
    CPose2d,           # by value, matches Rust's by-value argument
    ctypes.c_double,   # now_s
    ctypes.c_double,   # heading_override_rad (NaN = no override)
]

# Rebase a pre-generated replanner's clock to a new start time at activation.
_lib.tempo_replanner_rebase_time.restype  = None
_lib.tempo_replanner_rebase_time.argtypes = [ctypes.c_void_p, ctypes.c_double]

# c_bool is 1 byte in ctypes, matching Rust bool, no JNA 4-byte hazard here.
_lib.tempo_replanner_is_complete.restype  = ctypes.c_bool
_lib.tempo_replanner_is_complete.argtypes = [ctypes.c_void_p, ctypes.c_double]
_lib.tempo_replanner_is_stalled.restype   = ctypes.c_bool
_lib.tempo_replanner_is_stalled.argtypes  = [ctypes.c_void_p]
_lib.tempo_replanner_crossings_traversed.restype  = ctypes.c_bool
_lib.tempo_replanner_crossings_traversed.argtypes = [ctypes.c_void_p]
_lib.tempo_replanner_set_gains.restype  = None
_lib.tempo_replanner_set_gains.argtypes = [ctypes.c_void_p, ctypes.c_void_p]

# shared SimRun physics session: the integrator plus the seeded realism
# streams run in the core, so a seeded run is identical in every binding.
_lib.tempo_sim_physics_new.restype  = ctypes.c_void_p
_lib.tempo_sim_physics_new.argtypes = [
    ctypes.c_double, ctypes.c_double, ctypes.c_double,   # start pose
    ctypes.c_double, ctypes.c_double, ctypes.c_double,   # tick, lag, accel
    ctypes.c_double, ctypes.c_double, ctypes.c_double,   # odom xy/theta, jitter
    ctypes.c_uint64,                                     # seed
]
_lib.tempo_sim_physics_reported.restype  = ctypes.c_uint8
_lib.tempo_sim_physics_reported.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)]
_lib.tempo_sim_physics_step.restype  = ctypes.c_uint8
_lib.tempo_sim_physics_step.argtypes = [
    ctypes.c_void_p,
    ctypes.c_double, ctypes.c_double, ctypes.c_double,   # robot-frame command
    ctypes.POINTER(ctypes.c_double),                     # out[8]
]
_lib.tempo_sim_physics_free.restype  = None
_lib.tempo_sim_physics_free.argtypes = [ctypes.c_void_p]
_lib.tempo_replanner_replan_stats.restype  = None
_lib.tempo_replanner_replan_stats.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_uint32),
    ctypes.POINTER(ctypes.c_double),
    ctypes.POINTER(ctypes.c_bool),
]

_lib.tempo_replanner_leg_distance_fraction_v1.restype  = ctypes.c_double
_lib.tempo_replanner_leg_distance_fraction_v1.argtypes = [
    ctypes.c_void_p,
    ctypes.c_double,   # x_m
    ctypes.c_double,   # y_m
    ctypes.c_double,   # now_s
]

_lib.tempo_replanner_tracking_error.restype  = ctypes.c_double
_lib.tempo_replanner_tracking_error.argtypes = [
    ctypes.c_void_p,
    CPose2d,           # by value
    ctypes.c_double,   # now_s
]

_lib.tempo_replanner_planned_poses.restype  = ctypes.c_uint32
_lib.tempo_replanner_planned_poses.argtypes = [
    ctypes.c_void_p,
    ctypes.c_uint32,                    # max_count (u32, not c_size_t)
    ctypes.POINTER(ctypes.c_double),    # out buffer: x,y,heading triples
]

# fills out_headings with the planned per-sample TARGET heading (the baked
# rotation, not the path tangent). Used by conformance tests to verify rotation
# keyframes flow correctly through the ctypes ABI into the Rust core.
_lib.tempo_replanner_sample_headings.restype  = ctypes.c_uint32
_lib.tempo_replanner_sample_headings.argtypes = [
    ctypes.c_void_p,
    ctypes.c_uint32,                    # count
    ctypes.POINTER(ctypes.c_double),    # out buffer: one heading per sample
]

# custom-follower support (wrapper-side followers)
_lib.tempo_replanner_target_angular_velocity_v1.restype = ctypes.c_double
_lib.tempo_replanner_target_angular_velocity_v1.argtypes = [ctypes.c_void_p, ctypes.c_double]

_lib.tempo_replanner_target_state.restype  = ctypes.c_bool
_lib.tempo_replanner_target_state.argtypes = [
    ctypes.c_void_p,
    ctypes.c_double,                    # now_s
    ctypes.POINTER(CTargetState),       # out
]

_lib.tempo_replanner_compute.restype  = CRobotSpeeds
_lib.tempo_replanner_compute.argtypes = [
    ctypes.c_void_p,
    CPose2d,           # by value
    ctypes.c_double,   # now_s
    ctypes.c_double,   # heading_override_rad (NaN = no override)
]


# Core auto sequencer (tempo_auto_*).
# A robot configuration and an authored route as the core holds them
# (ffi.rs ROUTE-CONFIG block); tempo_auto_new_v2 builds a runtime from the
# pair. All on _lib, so other Python threads run while the core reads, resolves
# and builds.
_lib.tempo_config_new_v1.restype = ctypes.c_void_p
_lib.tempo_config_new_v1.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
_lib.tempo_config_free_v1.restype = None
_lib.tempo_config_free_v1.argtypes = [ctypes.c_void_p]
# 0; 1 with the level's refusal in the error slot; -1 on a null pointer.
_lib.tempo_config_speed_v1.restype = ctypes.c_int32
_lib.tempo_config_speed_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_uint8, ctypes.POINTER(ctypes.c_double)]
_lib.tempo_config_angular_v1.restype = ctypes.c_int32
_lib.tempo_config_angular_v1.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)]
# 1 when every route resolves the same under both, 0 when one may not, -1.
_lib.tempo_config_same_route_v1.restype = ctypes.c_int32
_lib.tempo_config_same_route_v1.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
# the warning where the config's measured limits differ from its drive model,
# written when it fits; its length, 0 for none, or -1.
_lib.tempo_config_measured_warning_v1.restype = ctypes.c_int32
_lib.tempo_config_measured_warning_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]
_lib.tempo_route_new_v1.restype = ctypes.c_void_p
_lib.tempo_route_new_v1.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
_lib.tempo_route_free_v1.restype = None
_lib.tempo_route_free_v1.argtypes = [ctypes.c_void_p]
# a runtime from a serialized route (tempo.sequencing-route/v1), as Tempo.warmup()
# builds its throwaway routes: only a serialized route names config.warmup.
_lib.tempo_auto_new.restype = ctypes.c_void_p
_lib.tempo_auto_new.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32, ctypes.c_uint8]
_lib.tempo_auto_new_v2.restype = ctypes.c_void_p
_lib.tempo_auto_new_v2.argtypes = [
    ctypes.c_void_p,                   # pack handle
    ctypes.c_void_p,                   # config handle
    ctypes.c_void_p,                   # route handle
    ctypes.c_uint8,                    # runtime alliance (0=Blue,1=Red,2=Neutral)
    ctypes.c_uint8,                    # planning mode (0 default, 1 replay, 2 robot)
    ctypes.c_double,                   # plan wait (s), NaN for the default
    ctypes.POINTER(ctypes.c_uint8),    # problem code out
]
# the serialized route the pair resolves to; its byte length, or -1.
_lib.tempo_route_json_v1.restype = ctypes.c_int32
_lib.tempo_route_json_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]
# the drive a Setlist runs from the robot's pose to a route's start, as a
# route handle, its one leg written to the 12 doubles; null with the problem
# code set (7: the start is off the field).
_lib.tempo_route_connector_v1.restype = ctypes.c_void_p
_lib.tempo_route_connector_v1.argtypes = [
    ctypes.c_void_p,                   # the next route's handle
    ctypes.c_void_p,                   # config handle
    ctypes.c_void_p,                   # pack handle, or null for no field check
    ctypes.POINTER(ctypes.c_double),   # start x, y, heading
    ctypes.c_double,                   # the robot's circumradius (m)
    ctypes.c_uint8,                    # 1 where the next route names no start heading
    ctypes.POINTER(ctypes.c_double),   # the leg out, 12 doubles, or null
    ctypes.POINTER(ctypes.c_uint8),    # problem code out
]
# a Setlist route ends moving into the route after it, named by its handles:
# 1 moving, 0 at rest, -1 with the error slot and the problem code set.
_lib.tempo_auto_flow_into_v2.restype = ctypes.c_int32
_lib.tempo_auto_flow_into_v2.argtypes = [
    ctypes.c_void_p,                   # auto handle
    ctypes.c_void_p,                   # the next route's handle
    ctypes.c_void_p,                   # config handle
    ctypes.c_double,                   # through fraction
    ctypes.c_uint8,                    # 1 where the next route names no start heading
    ctypes.c_uint8,                    # 1 where the join compares headings
    ctypes.c_double,                   # translation tolerance (m), NaN to read it
    ctypes.c_double,                   # rotation tolerance (rad), NaN to read it
    ctypes.POINTER(ctypes.c_uint8),    # problem code out
]

_lib.tempo_auto_warm.restype = ctypes.c_int32
_lib.tempo_auto_warm.argtypes = [ctypes.c_void_p]

# how the plans a warm-up asked for stand: landed and asked into out[0], out[1];
# 0, or -1 with the error slot set.
_lib.tempo_auto_warm_progress_v1.restype = ctypes.c_int32
_lib.tempo_auto_warm_progress_v1.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
_lib.tempo_auto_first_plan_source_v1.restype = ctypes.c_int32
_lib.tempo_auto_first_plan_source_v1.argtypes = [ctypes.c_void_p]

# the later legs' look-ahead plans alone, for a route whose first leg plans from
# the live pose: 1 asked, 0 while junctions are negotiated or once the auto
# runs, -1 with the error slot set.
_lib.tempo_auto_warm_later_legs_v1.restype = ctypes.c_int32
_lib.tempo_auto_warm_later_legs_v1.argtypes = [ctypes.c_void_p]

# the planning groups whose warm-up plan found no route: the first and last leg
# of each, two values a group, up to cap groups; returns how many, or -1 with
# the error slot set.
_lib.tempo_auto_warm_no_route_v1.restype = ctypes.c_int32
_lib.tempo_auto_warm_no_route_v1.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32), ctypes.c_int32]
# tempo_auto_warm for a disabled robot reporting the pose x, y, heading (the
# tick's frame) at now_s: bit 1 as tempo_auto_warm returns, bit 2 where the call
# asked for a plan of the first leg from that pose, bit 4 where nothing is left
# to plan for a robot that stays there; -1 with the error slot set.
_lib.tempo_auto_warm_from_v1.restype = ctypes.c_int32
_lib.tempo_auto_warm_from_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double]

# a Setlist join that carries speed (tempo_auto_flow_into_v2 above). flow_in:
# the route's first leg starts from the robot moving at the field-frame
# velocity and turn rate; 1 or 0. expect_entry: plan the first
# leg ahead from x, y, heading, vx, vy, omega; 1 asked, 0 not. planned_exit:
# where the last plan hands over, the same six values; 1 written, 0 none.
# flowed_out: vx, vy, omega and the handover distance a flowing route left;
# 1 written, 0 none.
_lib.tempo_auto_flow_in_v1.restype = ctypes.c_int32
_lib.tempo_auto_flow_in_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double]
_lib.tempo_auto_expect_entry_v1.restype = ctypes.c_int32
_lib.tempo_auto_expect_entry_v1.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)]
_lib.tempo_auto_planned_exit_v1.restype = ctypes.c_int32
_lib.tempo_auto_planned_exit_v1.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)]
_lib.tempo_auto_flowed_out_v1.restype = ctypes.c_int32
_lib.tempo_auto_flowed_out_v1.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)]

# the boot-time field bake for one alliance; -1 with the error slot set on failure.
_lib.tempo_auto_prebake_field.restype = ctypes.c_int32
_lib.tempo_auto_prebake_field.argtypes = [
    ctypes.c_void_p,                  # pack handle
    ctypes.c_uint8,                   # alliance (0=Blue, 1=Red)
    ctypes.c_double,                  # robot clearance radius (m)
    ctypes.POINTER(ctypes.c_double),  # footprint outline as x/y pairs
    ctypes.c_uint32,                  # footprint vertex count
    ctypes.c_uint8,                   # 1 when the outline is the radius's plain circle
    ctypes.c_uint64,                  # avoid mask
]

_lib.tempo_auto_set_auto_start.restype = ctypes.c_int32
_lib.tempo_auto_set_auto_start.argtypes = [ctypes.c_void_p, ctypes.c_double]

_lib.tempo_auto_await_start_reset_v1.restype = ctypes.c_int32
_lib.tempo_auto_await_start_reset_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double,
]

_lib.tempo_auto_tick.restype  = ctypes.c_int32
_lib.tempo_auto_tick.argtypes = [
    ctypes.c_void_p,
    ctypes.c_double,   # x_m
    ctypes.c_double,   # y_m
    ctypes.c_double,   # heading_rad
    ctypes.c_double,   # now_s
    ctypes.c_uint8,    # until (endWhen predicate, already evaluated)
    ctypes.c_uint64,   # when_bits (trigger Condition.when answers)
    ctypes.c_uint64,   # aim_when_bits (aim Condition.when answers)
    ctypes.POINTER(ctypes.c_double),  # aim_supplied (2 slots per aim; None ok)
    ctypes.c_uint32,   # aim_supplied_len
    ctypes.POINTER(ctypes.c_double),  # out_speeds [vx, vy, omega]
    ctypes.POINTER(ctypes.c_uint32),  # out_fired [segment, kind, index] triples
    ctypes.c_uint32,   # fired_cap
]

_lib.tempo_auto_tick_status.restype  = ctypes.c_int32
_lib.tempo_auto_tick_status.argtypes = (
    list(_lib.tempo_auto_tick.argtypes) + [
        ctypes.POINTER(ctypes.c_double),  # out_status (tempo_auto_status's slots)
        ctypes.c_uint32,                  # status_cap
    ])

_lib.tempo_auto_status.restype  = ctypes.c_int32
_lib.tempo_auto_status.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.POINTER(ctypes.c_double), ctypes.c_uint32]

_lib.tempo_run_below_the_loop.restype  = ctypes.c_uint8
_lib.tempo_run_below_the_loop.argtypes = []

# forget the drivetrain lag the routes measured and share; called as a config
# is applied
_lib.tempo_measured_lag_forget_v1.restype  = None
_lib.tempo_measured_lag_forget_v1.argtypes = []

_lib.tempo_run_beside_the_loop.restype  = ctypes.c_uint8
_lib.tempo_run_beside_the_loop.argtypes = []

_lib.tempo_auto_phase.restype  = ctypes.c_uint32
_lib.tempo_auto_phase.argtypes = [ctypes.c_void_p]

_lib.tempo_auto_current_segment.restype  = ctypes.c_uint32
_lib.tempo_auto_current_segment.argtypes = [ctypes.c_void_p]

_lib.tempo_auto_is_complete.restype  = ctypes.c_uint8
_lib.tempo_auto_is_complete.argtypes = [ctypes.c_void_p]

_lib.tempo_auto_notify_blocking_done.restype  = None
_lib.tempo_auto_notify_blocking_done.argtypes = [ctypes.c_void_p, ctypes.c_double]

# the robot's measured robot-relative motion [vx m/s, vy m/s, omega rad/s]: the
# route's first command, and the first after an arrive_with hand-off, steps from
# it within the leg's limits. 0, or -1 for a null handle.
_lib.tempo_auto_set_measured_motion_v1.restype  = ctypes.c_int32
_lib.tempo_auto_set_measured_motion_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double,
]

_lib.tempo_auto_record_output_v1.restype = ctypes.c_int32
_lib.tempo_auto_record_output_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
]

_lib.tempo_brake_output_v1.restype = ctypes.c_int32
_lib.tempo_brake_output_v1.argtypes = [
    ctypes.c_double, ctypes.c_double,
    ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
    ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
]

_lib.tempo_auto_notify_arrived.restype  = None
_lib.tempo_auto_notify_arrived.argtypes = [ctypes.c_void_p, ctypes.c_double]

_lib.tempo_auto_notify_failed.restype  = None
_lib.tempo_auto_notify_failed.argtypes = [ctypes.c_void_p, ctypes.c_double]

_lib.tempo_auto_notify_handoff_done.restype  = None
_lib.tempo_auto_notify_handoff_done.argtypes = [ctypes.c_void_p, ctypes.c_double]

_lib.tempo_auto_notify_handoff_refused.restype  = None
_lib.tempo_auto_notify_handoff_refused.argtypes = [ctypes.c_void_p, ctypes.c_double]

_lib.tempo_auto_runtime_start_pose.restype  = ctypes.c_uint8
_lib.tempo_auto_runtime_start_pose.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)]

_lib.tempo_auto_wedged.restype  = ctypes.c_uint8
_lib.tempo_auto_wedged.argtypes = [ctypes.c_void_p]

_lib.tempo_auto_expected_pose.restype  = ctypes.c_uint8
_lib.tempo_auto_expected_pose.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.POINTER(ctypes.c_double)]

_lib.tempo_auto_planned_poses.restype  = ctypes.c_uint32
_lib.tempo_auto_planned_poses.argtypes = [
    ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(ctypes.c_double)]

_lib.tempo_auto_planned_poses_ahead.restype  = ctypes.c_uint32
_lib.tempo_auto_planned_poses_ahead.argtypes = [
    ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(ctypes.c_double), ctypes.c_uint32]

_lib.tempo_auto_progress.restype  = ctypes.c_uint8
_lib.tempo_auto_progress.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.POINTER(ctypes.c_double)]

_lib.tempo_auto_current_target.restype  = ctypes.c_uint8
_lib.tempo_auto_current_target.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)]

# the console lines for the route's passed triggers the leg's arrival may fire,
# UTF-8, separated by '\n'. Writes at most `cap` bytes and returns the full
# length; 0 when there are none.
_lib.tempo_auto_passed_on_arrival_lines.restype  = ctypes.c_int32
_lib.tempo_auto_passed_on_arrival_lines.argtypes = [
    ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]

# runtime-frame end heading of the current segment; 0 for face-travel or none.
_lib.tempo_auto_current_target_heading.restype  = ctypes.c_uint8
_lib.tempo_auto_current_target_heading.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)]

_lib.tempo_auto_target_state.restype  = ctypes.c_uint8
_lib.tempo_auto_target_state.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.POINTER(ctypes.c_double)]

_lib.tempo_auto_control_reference.restype = ctypes.c_int32
_lib.tempo_auto_control_reference.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.POINTER(ctypes.c_double)]
_lib.tempo_replanner_control_reference.restype = ctypes.c_int32
_lib.tempo_replanner_control_reference.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.POINTER(ctypes.c_double)]

_lib.tempo_auto_replan_stats.restype  = None
_lib.tempo_auto_replan_stats.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_uint32),  # completed
    ctypes.POINTER(ctypes.c_double),  # last replan at (NaN = none)
    ctypes.POINTER(ctypes.c_uint8),   # failed latch
]

_lib.tempo_auto_segment_elapsed.restype  = ctypes.c_double
_lib.tempo_auto_segment_elapsed.argtypes = [ctypes.c_void_p, ctypes.c_double]

# Legs the sequencer dropped for want of a route / legs that drove but ended
# out of tolerance. Both write up to `cap` indices and return the total (which
# may exceed `cap`); `out` may be null to ask for the count alone.
_lib.tempo_auto_skipped_segments.restype  = ctypes.c_int32
_lib.tempo_auto_skipped_segments.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32), ctypes.c_int32]

_lib.tempo_auto_missed_segments.restype  = ctypes.c_int32
_lib.tempo_auto_missed_segments.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32), ctypes.c_int32]

# legs that failed: gave up, stalled, owed a crossing or had no route; same contract.
_lib.tempo_auto_failed_segments_v1.restype  = ctypes.c_int32
_lib.tempo_auto_failed_segments_v1.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32), ctypes.c_int32]

_lib.tempo_auto_drain_fired.restype  = ctypes.c_int32
_lib.tempo_auto_drain_fired.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32), ctypes.c_uint32]

_lib.tempo_auto_apply_gains.restype  = None
_lib.tempo_auto_apply_gains.argtypes = [
    ctypes.c_void_p,
    ctypes.c_double, ctypes.c_double, ctypes.c_double,  # kp/ki/kd xy
    ctypes.c_double, ctypes.c_double, ctypes.c_double,  # kp/ki/kd theta
]

_lib.tempo_auto_cancel.restype  = None
_lib.tempo_auto_cancel.argtypes = [ctypes.c_void_p]

_lib.tempo_auto_free.restype  = None
_lib.tempo_auto_free.argtypes = [ctypes.c_void_p]

# the logging items a route's runtime reports, one mask bit per item in the
# order of tests/fixtures/api/logging.json
_lib.tempo_auto_set_log_mask.restype = ctypes.c_int32
_lib.tempo_auto_set_log_mask.argtypes = [ctypes.c_void_p, ctypes.c_uint32]

_lib.tempo_auto_log_v1.restype = ctypes.c_int32
_lib.tempo_auto_log_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_double,
    ctypes.POINTER(ctypes.c_double), ctypes.c_uint32,  # out_frame, frame_cap
    ctypes.POINTER(ctypes.c_double), ctypes.c_uint32,  # out_events, event_cap
    ctypes.c_char_p, ctypes.c_uint32,                  # out_text, text_cap
]

_lib.tempo_auto_log_zones_v1.restype = ctypes.c_int32
_lib.tempo_auto_log_zones_v1.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_double), ctypes.c_uint32,  # out_points, points_cap
    ctypes.c_char_p, ctypes.c_uint32,                  # out_names, names_cap
    ctypes.POINTER(ctypes.c_uint32),                   # out_sizes[2]
]

# the per-tick reads, through a second handle to the same loaded library that
# keeps the GIL. ctypes.CDLL releases the GIL around every call, and with any
# other Python thread busy, taking it back can wait out the interpreter's
# switch interval (5 ms by default) on each call; a robot loop makes about ten
# of these reads. Each one copies fields out of a runtime or replanner: none
# takes a lock, plans or blocks, and the core never calls back into Python, so
# holding the GIL across them cannot deadlock. Everything that can plan (new,
# warm, tick) stays on _lib, where other threads run while the core works.
_fast: ctypes.PyDLL = ctypes.PyDLL(_lib._name, handle=_lib._handle)
for _name in (
    "tempo_auto_status",
    "tempo_auto_phase",
    "tempo_auto_current_segment",
    "tempo_auto_wedged",
    "tempo_auto_current_target",
    "tempo_auto_replan_stats",
    "tempo_auto_drain_fired",
    "tempo_auto_skipped_segments",
    "tempo_auto_missed_segments",
    "tempo_auto_failed_segments_v1",
    "tempo_auto_segment_elapsed",
    "tempo_auto_control_reference",
    "tempo_auto_expected_pose",
    "tempo_auto_log_v1",
    "tempo_auto_set_measured_motion_v1",
    "tempo_auto_record_output_v1",
    "tempo_replanner_is_complete",
    "tempo_replanner_target_angular_velocity_v1",
):
    getattr(_fast, _name).restype = getattr(_lib, _name).restype
    getattr(_fast, _name).argtypes = getattr(_lib, _name).argtypes
del _name

# the calls a route makes on every loop, without argtypes: each argument is
# handed over as the ctypes object it already is (a c_void_p handle, a c_double
# or c_uint64 the caller sets in place, a buffer), so ctypes converts none. On
# a roboRIO converting the arguments was half of each call: 69 against 34 us
# for tempo_auto_tick_status's 15, 40 against 14 us for tempo_auto_log_v1's 8
# (2026-11-04). A Python int passes as a C int, so only a 32-bit count or flag
# is passed as one. tempo_auto_tick_status plans, so it releases the GIL as
# _lib does; the log read copies fields, as _fast's do.
_lib_bare: ctypes.CDLL = ctypes.CDLL(_lib._name, handle=_lib._handle)
_lib_bare.tempo_auto_tick_status.restype = ctypes.c_int32
_fast_bare: ctypes.PyDLL = ctypes.PyDLL(_lib._name, handle=_lib._handle)
_fast_bare.tempo_auto_log_v1.restype = ctypes.c_int32


# Java parity: selected stack, learning snapshot, V5->V7 enable

# The core's planning workers: started from the calling thread, whose
# scheduling they take (Tempo.configure calls it on the main thread), and the
# urgent worker's nice value, INT32_MIN while none runs or where none is read.
_lib.tempo_pool_start_v1.restype = ctypes.c_uint32
_lib.tempo_pool_start_v1.argtypes = []
_lib.tempo_pool_urgent_nice_v1.restype = ctypes.c_int32
_lib.tempo_pool_urgent_nice_v1.argtypes = []

# Correctly rounded math for robot radii, footprint outlines and aim headings,
# on the GIL-keeping handle: live aims call atan2 every tick, and a pure
# function of two doubles never blocks or calls back.

for _math_name in ("tempo_math_sin_v1", "tempo_math_cos_v1"):
    getattr(_fast, _math_name).restype = ctypes.c_double
    getattr(_fast, _math_name).argtypes = [ctypes.c_double]
for _math_name in ("tempo_math_hypot_v1", "tempo_math_atan2_v1"):
    getattr(_fast, _math_name).restype = ctypes.c_double
    getattr(_fast, _math_name).argtypes = [ctypes.c_double, ctypes.c_double]
del _math_name

# A mecanum replanner's bound on a host-evaluated aim's turn over the next loop
# ([rate rad/s, acceleration rad/s^2], 0 without mecanum limits) and one aim
# step under it ([heading, rate]), both u8 status. Read every tick an aim steers
# a mecanum robot, so on the GIL-keeping handle: each copies values out of a
# replanner or is pure arithmetic, and neither blocks or calls back.
_lib.tempo_mecanum_limit_command_v1.restype = ctypes.c_uint8
_lib.tempo_mecanum_limit_command_v1.argtypes = [ctypes.c_double] * 6 + [ctypes.POINTER(ctypes.c_double)] * 3

_lib.tempo_replanner_aim_turn_limit_v1.restype = ctypes.c_uint8
_lib.tempo_replanner_aim_turn_limit_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.POINTER(ctypes.c_double),
]
_lib.tempo_aim_limited_step_v1.restype = ctypes.c_uint8
_lib.tempo_aim_limited_step_v1.argtypes = [
    ctypes.c_double,   # from_rad
    ctypes.c_double,   # target_rad
    ctypes.c_double,   # last_rate_rad_s
    ctypes.c_double,   # dt_s
    ctypes.c_double,   # rate_rad_s
    ctypes.c_double,   # acceleration_rad_s2
    ctypes.POINTER(ctypes.c_double),
]
for _name in ("tempo_replanner_aim_turn_limit_v1", "tempo_aim_limited_step_v1"):
    getattr(_fast, _name).restype = getattr(_lib, _name).restype
    getattr(_fast, _name).argtypes = getattr(_lib, _name).argtypes
del _name

# the calls a route makes on every loop, without argtypes: each argument is
# handed over as the ctypes object it already is (a c_void_p handle, a c_double
# or c_uint64 the caller sets in place, a buffer), so ctypes converts none. On
# a roboRIO converting the arguments was half of each call: 69 against 34 us
# for tempo_auto_tick_status's 15, 40 against 14 us for tempo_auto_log_v1's 8
# (2026-11-04). A Python int passes as a C int, so only a 32-bit count or flag
# is passed as one. tempo_auto_tick_status plans, so it releases the GIL as
# _lib does; the log read copies fields, as _fast's do.
_lib_bare: ctypes.CDLL = ctypes.CDLL(_lib._name, handle=_lib._handle)
_lib_bare.tempo_auto_tick_status.restype = ctypes.c_int32
_fast_bare: ctypes.PyDLL = ctypes.PyDLL(_lib._name, handle=_lib._handle)
_fast_bare.tempo_auto_log_v1.restype = ctypes.c_int32

# Calibration routines (ffi.rs CALIBRATION block): made from
# tempo.calibration-settings/v1, ticked every loop with the pose, the measured
# robot-relative speeds or null and the wheel positions (rad) or null; the tick
# writes the robot-relative command and returns 0 running, 1 finished,
# 2 stopped, -1 on error. The text functions return the length the text needs
# and write it only when it fits: text 0 the result JSON, 1 the report with its
# config line in the language given (0 Java, 1 Python, 2 C++), 2 the running
# routine's name.
_lib.tempo_calibration_new_v1.restype = ctypes.c_void_p
_lib.tempo_calibration_new_v1.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
_lib.tempo_calibration_free_v1.restype = None
_lib.tempo_calibration_free_v1.argtypes = [ctypes.c_void_p]
_lib.tempo_calibration_tick_v1.restype = ctypes.c_int32
_lib.tempo_calibration_tick_v1.argtypes = [
    ctypes.c_void_p,                   # calibration handle
    ctypes.c_double,                   # t (s)
    ctypes.POINTER(ctypes.c_double),   # pose x, y, heading
    ctypes.POINTER(ctypes.c_double),   # measured vx, vy, omega, or null
    ctypes.POINTER(ctypes.c_double),   # wheel positions (rad), or null
    ctypes.c_uint32,                   # wheel count
    ctypes.POINTER(ctypes.c_double),   # command out: vx, vy, omega
]
_lib.tempo_calibration_stop_v1.restype = ctypes.c_int32
_lib.tempo_calibration_stop_v1.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]
# whether the merged result was written to the saved file, with the reason
# where it was not; the report then says which.
_lib.tempo_calibration_saved_v1.restype = ctypes.c_int32
_lib.tempo_calibration_saved_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint32]
_lib.tempo_calibration_text_v1.restype = ctypes.c_int32
_lib.tempo_calibration_text_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint32]
# the result to save, keeping the readings of the previous file's bytes (or
# null) this run did not take.
_lib.tempo_calibration_merged_v1.restype = ctypes.c_int32
_lib.tempo_calibration_merged_v1.argtypes = [
    ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]

def last_error() -> str:
    """return the last native error string, or '(no error)'."""
    raw: bytes | None = _lib.tempo_last_error()
    return raw.decode("utf-8") if raw else "(no error)"
