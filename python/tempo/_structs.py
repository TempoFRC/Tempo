"""
ctypes Structure definitions mirroring Rust's #[repr(C)] types in ffi.rs.

alignment is applied automatically by ctypes using the platform's native C ABI
rules, the same rules Rust #[repr(C)] follows. Do not set _pack_ = 1.

key size notes (dev 64-bit vs RoboRIO 32-bit):
  - c_void_p  : 8 bytes (64-bit) / 4 bytes (32-bit)
  - c_double  : 8 bytes on all platforms
  - c_uint8   : 1 byte on all platforms
  - c_bool    : 1 byte on all platforms (JNA boolean uses 4)
  - c_uint64  : 8 bytes on all platforms
  - c_uint32  : 4 bytes on all platforms

CReplannerConfig total size differs between platforms due to c_void_p width;
ctypes computes the layout for each platform.
"""

import ctypes


class CPose2d(ctypes.Structure):
    _fields_ = [
        ("x_m",         ctypes.c_double),
        ("y_m",         ctypes.c_double),
        ("heading_rad", ctypes.c_double),
    ]


class CPoint2d(ctypes.Structure):
    _fields_ = [
        ("x_m", ctypes.c_double),
        ("y_m", ctypes.c_double),
    ]


class CRobotSpeeds(ctypes.Structure):
    _fields_ = [
        ("vx_mps",       ctypes.c_double),
        ("vy_mps",       ctypes.c_double),
        ("omega_rad_ps", ctypes.c_double),
    ]


class CTrajectoryConstraints(ctypes.Structure):
    _fields_ = [
        ("max_velocity_mps",      ctypes.c_double),
        ("max_acceleration_mps2", ctypes.c_double),
        ("max_centripetal_mps2",  ctypes.c_double),
        ("start_velocity_mps",    ctypes.c_double),
        ("end_velocity_mps",      ctypes.c_double),
        # Appended last to match the Rust struct's ABI-stable order; 0 = disabled.
        ("max_steer_rate_radps",  ctypes.c_double),
    ]


class CFollowerGains(ctypes.Structure):
    _fields_ = [
        ("kp_xy",    ctypes.c_double),
        ("ki_xy",    ctypes.c_double),
        ("kd_xy",    ctypes.c_double),
        ("kp_theta", ctypes.c_double),
        ("ki_theta", ctypes.c_double),
        ("kd_theta", ctypes.c_double),
    ]


class CRotationKeyframe(ctypes.Structure):
    # one pinned target heading at a fractional progress point. 3 x f64 = 24 bytes.
    # max_turn_rate_rad_s may be NaN to indicate "no cap".
    _fields_ = [
        ("at_fraction",         ctypes.c_double),
        ("angle_rad",           ctypes.c_double),
        ("max_turn_rate_rad_s", ctypes.c_double),
    ]


class CReplanSettings(ctypes.Structure):
    # c_bool + 7 bytes padding + 3 x c_double + c_bool + c_uint8 + 6 bytes tail
    # padding = 40 bytes
    _fields_ = [
        ("enabled",                    ctypes.c_bool),
        ("tracking_error_threshold_m", ctypes.c_double),
        ("min_interval_s",             ctypes.c_double),
        ("blend_duration_s",           ctypes.c_double),
        ("async_replan",               ctypes.c_bool),
        ("mode",                       ctypes.c_uint8),  # ReplanMode.code
    ]


class CExtraRect(ctypes.Structure):
    # 4 x f64 = 32 bytes. There is no per-zone alliance field: avoid zones
    # apply to every alliance.
    _fields_ = [
        ("min_x", ctypes.c_double),
        ("min_y", ctypes.c_double),
        ("max_x", ctypes.c_double),
        ("max_y", ctypes.c_double),
    ]


class CExtraCircle(ctypes.Structure):
    # 3 x f64 = 24 bytes
    _fields_ = [
        ("center_x", ctypes.c_double),
        ("center_y", ctypes.c_double),
        ("radius_m", ctypes.c_double),
    ]


class CCrossing(ctypes.Structure):
    """Mirror of Rust CCrossing { u32 terrain_index; f64 allowance_m }."""
    _fields_ = [("terrain_index", ctypes.c_uint32), ("allowance_m", ctypes.c_double)]


class CCrossingTarget(ctypes.Structure):
    """target metadata indexed by the position of a crossing in its ordered list."""
    _fields_ = [
        ("crossing_index", ctypes.c_uint32),
        ("target_x_m", ctypes.c_double),
        ("target_y_m", ctypes.c_double),
        ("heading_rad", ctypes.c_double),
    ]


class CRobotExtension(ctypes.Structure):
    # 4 x f64 = 32 bytes
    _fields_ = [
        ("front_m", ctypes.c_double),
        ("back_m", ctypes.c_double),
        ("left_m", ctypes.c_double),
        ("right_m", ctypes.c_double),
    ]


class CTargetState(ctypes.Structure):
    # reference state a follower is tracking, written by
    # tempo_replanner_target_state. 6 x f64 = 48 bytes.
    _fields_ = [
        ("x_m",          ctypes.c_double),
        ("y_m",          ctypes.c_double),
        ("heading_rad",  ctypes.c_double),
        ("vx_mps",       ctypes.c_double),
        ("vy_mps",       ctypes.c_double),
        ("arc_length_m", ctypes.c_double),
    ]


class CReplannerConfig(ctypes.Structure):
    """
    Mirror of Rust CReplannerConfig. Field order must match the Rust struct exactly.
    Adding/reordering fields on the Rust side requires updating this class.
    avoid (keep-out) and keep-in arrays both reuse CExtraRect / CExtraCircle.
    """
    _fields_ = [
        ("pack",                  ctypes.c_void_p),
        ("alliance",              ctypes.c_uint8),
        ("robot_radius_m",        ctypes.c_double),
        ("footprint_vertices_ptr", ctypes.c_void_p),
        ("footprint_vertex_count", ctypes.c_uint32),
        ("extension",             CRobotExtension),
        ("constraints",           CTrajectoryConstraints),
        ("gains",                 CFollowerGains),
        # Rotation: start heading + face-travel flag + a contiguous array of
        # CRotationKeyframe (kept alive by the caller for the FFI call's lifetime).
        # Field order must match the Rust CReplannerConfig exactly.
        ("start_heading_rad",     ctypes.c_double),
        ("face_travel",           ctypes.c_bool),    # 1 byte, like Rust bool
        ("rotation_keyframes_ptr",   ctypes.POINTER(CRotationKeyframe)),
        ("rotation_keyframe_count",  ctypes.c_uint32),
        ("end_position",          CPoint2d),
        ("settings",              CReplanSettings),
        ("start_pose",            CPose2d),
        ("start_time_s",          ctypes.c_double),
        ("avoid_zone_mask",       ctypes.c_uint64),
        ("extra_rects_ptr",       ctypes.c_void_p),
        ("extra_rect_count",      ctypes.c_uint32),
        ("extra_circles_ptr",     ctypes.c_void_p),
        ("extra_circle_count",    ctypes.c_uint32),
        ("keep_in_rects_ptr",     ctypes.c_void_p),
        ("keep_in_rect_count",    ctypes.c_uint32),
        ("keep_in_circles_ptr",   ctypes.c_void_p),
        ("keep_in_circle_count",  ctypes.c_uint32),
        # ordered terrain crossings this segment threads through (Composer's
        # .cross(id, allowance)), or null. Crossings are ordered and stackable,
        # each with its own detour allowance. Empty / null => cross nothing
        # (route around all terrain). Resolve ids via
        # tempo_pack_terrain_index_by_id.
        ("cross_order_ptr",       ctypes.c_void_p),
        ("cross_order_count",     ctypes.c_uint32),
        # Per-terrain speed caps (m/s), indexed like pack.terrain[]; null / shorter
        # array => no cap for the missing tail. Non-finite / <= 0 => no cap.
        ("terrain_cross_speed_ptr",   ctypes.c_void_p),
        ("terrain_cross_speed_count", ctypes.c_uint32),
        ("follower_kind",         ctypes.c_uint8),   # 0=holonomic standard, 2=tank standard
        ("lookahead_m",           ctypes.c_double),  # reserved; ignored by standard control
        ("track_m",               ctypes.c_double),  # track width for Differential
        ("curve_mode",            ctypes.c_uint8),   # 0=Smooth 1=Straight
        # Chassis max angular velocity (rad/s); 0 = unset. Appended last to match the
        # Rust struct's ABI-stable order. Slew-limits the reference heading (holonomic).
        ("max_angular_velocity_rad_s", ctypes.c_double),
        # Follower feedforward latency lead (s); 0 = none. Cancels residual along-track lag.
        ("follower_latency_s", ctypes.c_double),
    ]
