"""
Replanner: runs a planned trajectory to completion, calling into the Rust core.

one Replanner represents one planned path (start -> end). Build it with
Replanner.build(), tick it every 20ms, and close() when done.
"""

from __future__ import annotations
import ctypes
import math
import operator
from dataclasses import dataclass
from typing import Any, Optional, List, Sequence, TYPE_CHECKING

from ._native import _fast, _lib, last_error
from . import _core_math, _wpilib_version
from ._structs import (
    CPose2d, CPoint2d, CReplannerConfig, CExtraRect, CExtraCircle,
    CTargetState, CRotationKeyframe, CCrossing, CCrossingTarget,
)
from .types import TempoException
from ._geometry import _Pose, _Point, _Speeds, as_point, as_pose, out_pose, out_poses, out_speeds
from ._heading_spec import HeadingSpec
from .control_law import Control
from ._control_session import ControlSession
from .keep_in import KeepIn
from .avoid_zone import AvoidZone
from .aim_evaluator import AimEvaluator
from .robot_extension import RobotExtension
if TYPE_CHECKING:
    from wpimath.geometry import Pose2d, Translation2d  # type: ignore[import]
    from wpimath.kinematics import ChassisSpeeds  # type: ignore[import]

    from .game_pack import GamePack
    from .config import _ResolvedConfig
    from .alliance import Alliance
    from ._aim import Aim

# matches the native pose sampler's maximum output count.
_POSE_SAMPLE_CAP = 65_536


@dataclass
class AvoidRectSpec:
    """deprecated: use :class:`tempo.AvoidZone` (rectangle/circle/square).

    retained for backward compatibility. The ``alliance`` field is ignored:
    avoid zones are not alliance-filtered."""
    min_x: float
    min_y: float
    max_x: float
    max_y: float
    alliance: "Optional[Alliance]" = None


def _split_avoid_zones(zones):
    """split avoid zones into (rectangles, circles) as plain coordinate tuples.

    Accepts :class:`AvoidZone` variants (rectangle/circle/square) and the legacy
    :class:`AvoidRectSpec`. Squares are converted to rectangles, matching Java/C++.
    """
    rects = []    # (min_x, min_y, max_x, max_y)
    circles = []  # (center_x, center_y, radius_m)
    for z in zones:
        if isinstance(z, AvoidZone.Rectangle):
            rects.append((z.min_x_m, z.min_y_m, z.max_x_m, z.max_y_m))
        elif isinstance(z, AvoidZone.Square):
            half = z.side_length_m / 2.0
            rects.append((z.center_x_m - half, z.center_y_m - half,
                          z.center_x_m + half, z.center_y_m + half))
        elif isinstance(z, AvoidZone.Circle):
            circles.append((z.center_x_m, z.center_y_m, z.radius_m))
        elif isinstance(z, AvoidRectSpec):  # legacy
            rects.append((z.min_x, z.min_y, z.max_x, z.max_y))
        else:
            raise TypeError(f"unknown avoid zone type: {type(z)}")
    return rects, circles


class Replanner:
    """
    Wraps the native Rust Replanner handle. Call tick() every 20ms.

    Rotation:
      the deterministic :class:`HeadingSpec` (start heading + keyframes, or
      face-travel) is baked into the native trajectory in Rust.
      Reactive rotation targets (aim targets, live suppliers, trigger-gated
      activations) are evaluated here in Python each tick by a
      :class:`AimEvaluator`; the resolved heading is passed as a
      per-tick override (NaN when no reactive target is active). A ``passed``
      aim on an element at or past the end position, or closer to it than the
      config's default translation tolerance, arms once the robot's projection
      onto the segment comes within that tolerance of the end.
    """

    def __init__(
        self, handle: int, rotation: HeadingSpec, follow_mode=None,
        reactive_eval: "Optional[AimEvaluator]" = None,
    ) -> None:
        self._handle: int = handle
        self._rotation = rotation
        self._follow_mode = follow_mode if follow_mode is not None else Control.standard()
        self._reactive_eval = reactive_eval
        if reactive_eval is not None:
            reactive_eval._progress_from(self._leg_distance_fraction)
            reactive_eval._planned_from(self._planned_heading_rad)
        self._control_session = ControlSession()
        self._control_reference = (ctypes.c_double * 7)()
        # tick's pose argument. It goes by value, so ctypes copies it into the
        # call and one struct can be refilled every tick.
        self._c_pose = CPose2d()
        # the aim turn limit's [rate, acceleration], refilled each read.
        self._aim_limit = (ctypes.c_double * 2)()

    @staticmethod
    def build(
        pack: "GamePack",
        config: "_ResolvedConfig",
        alliance: "Alliance",
        rotation: "HeadingSpec | float | Any | None",
        start_pose: "Pose2d",
        end_position: "Translation2d",
        start_time_s: float,
        avoid_zone_mask: Optional[int] = None,
        custom_avoid_zones: Optional[List] = None,
        keep_in: Optional[List] = None,
        follow_mode=None,
        curve_style=None,
        *,
        via_points: Sequence["Translation2d"] = (),
        via_speed_caps: Sequence[float] = (),
        aims: "Optional[List[Aim]]" = None,
        reactive_flip_center: "Optional[Translation2d]" = None,
        extension: Optional[RobotExtension] = None,
        cross_order: "Optional[Sequence[tuple]]" = None,
    ) -> "Replanner":
        """plan a drive from ``start_pose`` (a wpimath ``Pose2d``) to
        ``end_position`` (a wpimath ``Translation2d``); ``(x, y, heading_rad)``
        and ``(x, y)`` tuples are accepted too.

        ``rotation`` is the heading to arrive at, a float in radians or a
        wpimath ``Rotation2d``, or ``None`` to hold the start heading. A
        ``HeadingSpec`` passes a whole baked profile through.
        """
        _wpilib_version.require()
        start_pose = as_pose(start_pose, "start pose")
        end_position = as_point(end_position, "end position")
        via_points = [as_point(v, "via point") for v in via_points]
        if reactive_flip_center is not None:
            reactive_flip_center = as_point(reactive_flip_center, "mirroring center")
        if not isinstance(rotation, HeadingSpec):
            rotation = _ending(rotation, start_pose.heading_rad)
        if avoid_zone_mask is None:
            avoid_zone_mask = pack._default_avoid_mask_value()
        if custom_avoid_zones is None:
            custom_avoid_zones = []
        if keep_in is None:
            keep_in = []
        if follow_mode is None:
            follow_mode = Control.standard()

        cfg = CReplannerConfig()
        cfg.pack = pack.handle()
        cfg.alliance = alliance.code

        cfg.robot_radius_m = config.robot_radius_m
        plan_extension = extension or RobotExtension.none()
        cfg.extension.front_m = plan_extension.front_m
        cfg.extension.back_m = plan_extension.back_m
        cfg.extension.left_m = plan_extension.left_m
        cfg.extension.right_m = plan_extension.right_m

        footprint_arr = None
        footprint = config.resolved_footprint()._vertices
        if aims and footprint and all(math.isfinite(p.x_m) and math.isfinite(p.y_m) for p in footprint):
            # Host-evaluated aims can choose any yaw. Bound the core's extension
            # slabs by the outline's cross-axis extent, then sweep their disk.
            min_x, max_x = min(p.x_m for p in footprint), max(p.x_m for p in footprint)
            min_y, max_y = min(p.y_m for p in footprint), max(p.y_m for p in footprint)
            reach_x, reach_y = max(abs(min_x), abs(max_x)), max(abs(min_y), abs(max_y))
            radius = max(config.robot_radius_m, *(_core_math.hypot(p.x_m, p.y_m) for p in footprint))
            for growth, along, across in (
                (plan_extension.front_m, max_x + plan_extension.front_m, reach_y),
                (plan_extension.back_m, min_x - plan_extension.back_m, reach_y),
                (plan_extension.left_m, max_y + plan_extension.left_m, reach_x),
                (plan_extension.right_m, min_y - plan_extension.right_m, reach_x),
            ):
                if growth > 0:
                    radius = max(radius, _core_math.hypot(along, across))
            cfg.robot_radius_m = radius
        elif footprint and (not plan_extension.is_none or not _is_plain_circular_footprint(footprint, config.robot_radius_m)):
            footprint_arr = (CPoint2d * len(footprint))()
            for i, p in enumerate(footprint):
                footprint_arr[i].x_m = p.x_m
                footprint_arr[i].y_m = p.y_m
            cfg.footprint_vertices_ptr = ctypes.addressof(footprint_arr)
            cfg.footprint_vertex_count = len(footprint)

        # the limits lowered to the drivetrain's own, as a route's plan takes them
        from ._route_config import within_drivetrain
        c, robot_angular = within_drivetrain(config)
        cfg.constraints.max_velocity_mps      = c.max_velocity_mps
        cfg.constraints.max_acceleration_mps2 = c.max_acceleration_mps2
        cfg.constraints.max_centripetal_mps2  = c.max_centripetal_mps2
        cfg.constraints.start_velocity_mps    = c.start_velocity_mps
        cfg.constraints.end_velocity_mps      = c.end_velocity_mps
        cfg.constraints.max_steer_rate_radps  = c.max_steer_rate_radps

        g = config.gains
        cfg.gains.kp_xy    = g.kp_xy
        cfg.gains.ki_xy    = g.ki_xy
        cfg.gains.kd_xy    = g.kd_xy
        cfg.gains.kp_theta = g.kp_theta
        cfg.gains.ki_theta = g.ki_theta
        cfg.gains.kd_theta = g.kd_theta

        # Rotation: bake the HeadingSpec's heading profile into the config.
        # start_heading_rad + face_travel are scalars; the keyframes are
        # marshalled into a contiguous CRotationKeyframe array below (kept alive
        # for the native call's lifetime, like extra_rects).
        cfg.start_heading_rad = rotation.start_heading_rad
        cfg.face_travel = bool(rotation.face_travel)

        rotation_kfs_arr = None
        if rotation.keyframes:
            rotation_kfs_arr = (CRotationKeyframe * len(rotation.keyframes))()
            for i, kf in enumerate(rotation.keyframes):
                rotation_kfs_arr[i].at_fraction = kf.at_fraction
                rotation_kfs_arr[i].angle_rad = kf.angle_rad
                # None cap -> NaN sentinel on the wire.
                rotation_kfs_arr[i].max_turn_rate_rad_s = (
                    float("nan") if kf.max_turn_rate_rad_s is None
                    else kf.max_turn_rate_rad_s
                )
            cfg.rotation_keyframes_ptr = ctypes.cast(
                rotation_kfs_arr, ctypes.POINTER(CRotationKeyframe)
            )
            cfg.rotation_keyframe_count = len(rotation.keyframes)

        cfg.end_position.x_m = end_position.x_m
        cfg.end_position.y_m = end_position.y_m

        s = config.replan_settings
        cfg.settings.enabled                    = s.enabled
        cfg.settings.tracking_error_threshold_m = s.tracking_error_threshold_m
        cfg.settings.min_interval_s             = s.min_interval_s
        cfg.settings.blend_duration_s           = s.blend_duration_s
        cfg.settings.async_replan               = s.async_replan
        cfg.settings.mode                       = s.mode.code

        cfg.start_pose.x_m         = start_pose.x_m
        cfg.start_pose.y_m         = start_pose.y_m
        cfg.start_pose.heading_rad = start_pose.heading_rad

        cfg.start_time_s    = start_time_s
        cfg.avoid_zone_mask = avoid_zone_mask

        # Terrain crossing: resolve the segment's ordered .cross(Terrain)
        # list to a CCrossing[] over pack.terrain[] (order + duplicates preserved),
        # and, when TerrainConfigs caps a crossed terrain, a parallel
        # per-terrain speed-cap array (indexed like pack.terrain[]). Terrain
        # absent from cross_order stays a hard obstacle. An unknown id raises
        # rather than dropping the crossing from the route. Both arrays stay
        # alive for the FFI call's lifetime.
        cross_arr = None
        cross_targets_arr = None
        terrain_speed_arr = None
        if cross_order:
            from .terrain import _crossing_parts
            resolved = []
            targets = []
            capped: dict = {}   # terrain index -> cap m/s
            terrain_cfg = getattr(config, "terrain", None)
            for order_index, crossing in enumerate(cross_order):
                tid, allow, target, heading = _crossing_parts(crossing)
                i = pack._terrain_index(tid)
                if i < 0:
                    raise TempoException(
                        f"crossing terrain '{tid}' is not in the loaded game pack;"
                        " check the id against the pack's [[terrain]] ids")
                if i >= 64:
                    raise TempoException(
                        f"crossing terrain '{tid}' is beyond the 64-terrain"
                        " crossable mask cap")
                resolved.append((i, float(allow)))
                if target is not None:
                    targets.append(CCrossingTarget(
                        crossing_index=order_index, target_x_m=target.x_m,
                        target_y_m=target.y_m,
                        heading_rad=math.nan if heading is None else heading,
                    ))
                if terrain_cfg is not None:
                    cap = terrain_cfg.cap_for(tid)
                    if math.isfinite(cap) and cap > 0.0:
                        capped[i] = cap
            if resolved:
                cross_arr = (CCrossing * len(resolved))()
                for j, (i, allow) in enumerate(resolved):
                    cross_arr[j].terrain_index = i
                    cross_arr[j].allowance_m = allow
                cfg.cross_order_ptr = ctypes.cast(cross_arr, ctypes.c_void_p)
                cfg.cross_order_count = len(resolved)
            if targets:
                cross_targets_arr = (CCrossingTarget * len(targets))(*targets)
            if capped:
                # indexed like the pack's terrain list, so it runs to the last
                # capped index; uncapped entries stay INFINITY ("full speed").
                count = max(capped) + 1
                terrain_speed_arr = (ctypes.c_double * count)()
                for j in range(count):
                    terrain_speed_arr[j] = capped.get(j, float("inf"))
                cfg.terrain_cross_speed_ptr = ctypes.addressof(terrain_speed_arr)
                cfg.terrain_cross_speed_count = count

        cfg.follower_kind = follow_mode._kind_code
        # the reserved scalar retains its native field name for C layout parity.
        cfg.lookahead_m = follow_mode.scalar
        # Differential track width: an explicit one wins; otherwise (Control.standard()
        # with no arg) read it from the configured differential drivetrain.
        track = follow_mode.track_m
        if follow_mode._kind_code == Control.Base.DIFFERENTIAL.value and track <= 0.0:
            track = config.track_width_m
            if track <= 0.0:
                raise ValueError(
                    "Control.standard() needs a differential drivetrain configured with "
                    "TempoConfig.with_tank(...), or an explicit track width")
        cfg.track_m = track
        cfg.curve_mode = curve_style.code if curve_style is not None else 0
        # Authored angular limits can lower the robot-wide caps. Zero inherits.
        def angular_limit(authored: float, robot: float) -> float:
            if not math.isfinite(authored) or authored < 0:
                raise ValueError("angular limits must be finite and non-negative")
            return min(authored, robot if robot > 0 else math.inf) if authored > 0 else robot
        cfg.max_angular_velocity_rad_s = angular_limit(c.max_angular_velocity_rad_s, robot_angular[0])
        angular_acceleration = angular_limit(c.max_angular_acceleration_rad_s2, robot_angular[1])
        # Robot-wide follower latency lead (s); 0 = none. Leads the time-controlled
        # follower's feedforward so the robot sits on the commanded position.
        cfg.follower_latency_s = config.follower_latency_s

        # allocate native arrays for custom avoid zones (rectangles + circles).
        # the arrays must stay alive for the duration of this call. Squares are
        # folded into rectangles by _split_avoid_zones, matching Java/C++.
        avoid_rects, avoid_circles = _split_avoid_zones(custom_avoid_zones)
        extra_rects_arr = None
        extra_circles_arr = None
        if avoid_rects:
            extra_rects_arr = (CExtraRect * len(avoid_rects))()
            for i, (min_x, min_y, max_x, max_y) in enumerate(avoid_rects):
                extra_rects_arr[i].min_x = min_x
                extra_rects_arr[i].min_y = min_y
                extra_rects_arr[i].max_x = max_x
                extra_rects_arr[i].max_y = max_y
            cfg.extra_rects_ptr  = ctypes.addressof(extra_rects_arr)
            cfg.extra_rect_count = len(avoid_rects)
        if avoid_circles:
            extra_circles_arr = (CExtraCircle * len(avoid_circles))()
            for i, (cx, cy, r) in enumerate(avoid_circles):
                extra_circles_arr[i].center_x = cx
                extra_circles_arr[i].center_y = cy
                extra_circles_arr[i].radius_m = r
            cfg.extra_circles_ptr  = ctypes.addressof(extra_circles_arr)
            cfg.extra_circle_count = len(avoid_circles)

        # Keep-in regions: the route must stay inside all of them. Split into
        # rectangles and circles, each reusing the CExtraRect / CExtraCircle layout.
        keep_in_rects_arr = None
        keep_in_circles_arr = None
        if keep_in:
            k_rects = [k for k in keep_in if isinstance(k, KeepIn.Rectangle)]
            k_circles = [k for k in keep_in if isinstance(k, KeepIn.Circle)]
            if k_rects:
                keep_in_rects_arr = (CExtraRect * len(k_rects))()
                for i, r in enumerate(k_rects):
                    keep_in_rects_arr[i].min_x = r.min_x_m
                    keep_in_rects_arr[i].min_y = r.min_y_m
                    keep_in_rects_arr[i].max_x = r.max_x_m
                    keep_in_rects_arr[i].max_y = r.max_y_m
                cfg.keep_in_rects_ptr  = ctypes.addressof(keep_in_rects_arr)
                cfg.keep_in_rect_count = len(k_rects)
            if k_circles:
                keep_in_circles_arr = (CExtraCircle * len(k_circles))()
                for i, c in enumerate(k_circles):
                    keep_in_circles_arr[i].center_x = c.center_x_m
                    keep_in_circles_arr[i].center_y = c.center_y_m
                    keep_in_circles_arr[i].radius_m = c.radius_m
                cfg.keep_in_circles_ptr  = ctypes.addressof(keep_in_circles_arr)
                cfg.keep_in_circle_count = len(k_circles)

        vias_arr = None
        caps_arr = None
        via_count = len(via_points) if via_points else 0
        if via_points:
            # build a CPoint2d array from the via-point list and keep it alive
            # through the FFI call (the Rust side copies the data immediately).
            vias_arr = (CPoint2d * len(via_points))()
            for i, vp in enumerate(via_points):
                vias_arr[i].x_m = vp.x_m
                vias_arr[i].y_m = vp.y_m
            # A merged group has one spline and profile. Carry each interior via's
            # flow-through fraction as a per-point speed cap.
            caps = [
                via_speed_caps[i] if i < len(via_speed_caps) else math.inf
                for i in range(len(via_points))
            ]
            if any(math.isfinite(c) for c in caps):
                caps_arr = (ctypes.c_double * len(via_points))(*caps)
        target_count = len(cross_targets_arr) if cross_targets_arr is not None else 0
        mecanum = config.mecanum
        if mecanum is not None:
            # Fixed aim records use runtime-frame coordinates.
            planned_aims = [aim for aim in (aims or []) if AimEvaluator._is_planned(aim)]
            aim_values = []
            for aim in planned_aims:
                point = aim.point if aim.point is not None else aim.pose
                aim_values.extend((math.nan if point is None else point.x_m,
                    math.nan if point is None else point.y_m,
                    aim.heading_rad if point is None else 0.0,
                    aim.at_fraction if aim.at_fraction is not None else 0.0,
                    aim.until_fraction if aim.until_fraction is not None else math.nan,
                    aim.turn_rate_rad_s if aim.turn_rate_rad_s is not None else math.nan))
            aim_records = (ctypes.c_double * len(aim_values))(*aim_values)
            turn_radius = mecanum.turn_radius_m()
            handle = _lib.tempo_replanner_new_mecanum_v2(
                ctypes.byref(cfg), vias_arr, caps_arr, via_count,
                cross_targets_arr, target_count,
                angular_acceleration, config.obstacle_margin_m,
                mecanum.strafe_efficiency,
                math.nan if turn_radius is None else turn_radius,
                1 if aims else 0, mecanum.mecanum_margin, aim_records, len(planned_aims),
            )
        else:
            handle = _lib.tempo_replanner_new_with_margin_v1(
                ctypes.byref(cfg), vias_arr, caps_arr, via_count,
                cross_targets_arr, target_count,
                angular_acceleration, config.obstacle_margin_m,
            )
        # the native arrays above are kept alive (local refs) until after
        # the FFI call returns and the Rust side copies them.
        if not handle:
            raise TempoException(f"Failed to build replanner: {last_error()}")

        # build the reactive evaluator for any non-bakeable rotation targets.
        eval_ = None
        if aims:
            seg_start = _Point(start_pose.x_m, start_pose.y_m)
            eval_ = AimEvaluator(
                list(aims), pack, seg_start, end_position,
                reactive_flip_center, config.default_translation_tolerance_m,
                cfg.max_angular_velocity_rad_s,
            )

        replanner = Replanner(handle, rotation, follow_mode, eval_)
        if mecanum is not None and eval_ is not None:
            # the wheels bound a mecanum robot's turn, so its aims steer under
            # that bound.
            eval_._planned_aims = True
            eval_._fixed_aims_planned = not rotation.face_travel
            eval_._planned_rate = lambda now_s: _fast.tempo_replanner_target_angular_velocity_v1(handle, now_s)
            eval_._rotation_tolerance_rad = config.default_rotation_tolerance_rad
            eval_._turn_limit_from(replanner._aim_turn_limit)
        return replanner

    def tick(self, pose: "Pose2d", now_s: float) -> "ChassisSpeeds":
        """compute robot-relative chassis speeds for this tick from the robot's
        field pose, a wpimath ``Pose2d``. Call every 20ms."""
        _wpilib_version.require()
        return out_speeds(self._tick(as_pose(pose, "pose"), now_s))

    def _tick(self, pose: _Pose, now_s: float) -> _Speeds:
        self._check_open()
        override_rad = self._compute_heading_override(pose, now_s)
        # filled after the override: its aim suppliers are robot code, which
        # could tick this replanner again.
        c_pose = self._c_pose
        c_pose.x_m = pose.x_m
        c_pose.y_m = pose.y_m
        c_pose.heading_rad = pose.heading_rad
        result = _lib.tempo_replanner_tick(self._handle, c_pose, now_s, override_rad)
        return _Speeds(result.vx_mps, result.vy_mps, result.omega_rad_ps)

    def _has_hook(self) -> bool:
        """True if this segment has a Python-side follower hook (custom or filter)."""
        return self._follow_mode._has_hook

    def _tick_hooked(self, pose: _Pose, now_s: float, segment_elapsed_s: float) -> _Speeds:
        """Drive one tick through a follow-mode hook (custom follower or output
        filter): compute the built-in command and the planned reference, hand
        both to the hook, and return the command it produces."""
        self._check_open()
        if not self._follow_mode._has_hook:
            raise TempoException("tick_hooked called on a Replanner without a hook")

        c_pose = CPose2d(x_m=pose.x_m, y_m=pose.y_m, heading_rad=pose.heading_rad)
        override_rad = self._compute_heading_override(pose, now_s)

        # the command Tempo's built-in follower would issue.
        builtin = _lib.tempo_replanner_compute(self._handle, c_pose, now_s, override_rad)
        tempo_command = _Speeds(builtin.vx_mps, builtin.vy_mps, builtin.omega_rad_ps)

        status = _lib.tempo_replanner_control_reference(self._handle, now_s, self._control_reference)
        try:
            return self._control_session.compute(
                self._follow_mode, 0, pose, now_s, segment_elapsed_s, tempo_command,
                self._control_reference, status)
        except Exception:
            self.close()
            raise

    def rebase(self, now_s: float) -> None:
        """Rebase this replanner's wall-clock time origin to ``now_s``.

        Call at activation for a cached replanner so its follower starts at
        ``t_into = 0``. Otherwise, time spent cached advances the follower along
        the path before the first tick. Preserves the route, follower strategy,
        and via progress.
        """
        self._check_open()
        _lib.tempo_replanner_rebase_time(self._handle, now_s)

    def is_complete(self, now_s: float) -> bool:
        self._check_open()
        return bool(_fast.tempo_replanner_is_complete(self._handle, now_s))

    def is_stalled(self) -> bool:
        """True once the robot is wedged: commanded to move but not progressing.

        Latches until a new segment (new Replanner) is built. Treat it as a
        segment failure (run the fail-case) rather
        than waiting out the time-based :meth:`is_complete` clock, which never
        fires while the replanner re-routes in place.
        """
        self._check_open()
        return bool(_lib.tempo_replanner_is_stalled(self._handle))

    def crossings_traversed(self) -> bool:
        """True when every crossing this leg authored has been driven through.

        an authored ``.cross(id)`` is an obligation that holds a leg in DRIVING,
        not a hint to the planner. Legs that authored no crossing always answer
        True.
        """
        self._check_open()
        return bool(_lib.tempo_replanner_crossings_traversed(self._handle))

    def _set_gains(self, gains) -> None:
        """replace the follower gains live: survives replans. TempoAuto's hook."""
        import ctypes
        from ._structs import CFollowerGains
        c = CFollowerGains(
            kp_xy=gains.kp_xy, ki_xy=gains.ki_xy, kd_xy=gains.kd_xy,
            kp_theta=gains.kp_theta, ki_theta=gains.ki_theta, kd_theta=gains.kd_theta)
        _lib.tempo_replanner_set_gains(self._handle, ctypes.byref(c))

    def _replan_stats(self) -> tuple:
        """(completed, last_replan_s | None, failed): observability, read by TempoAuto."""
        import ctypes
        completed = ctypes.c_uint32(0)
        last = ctypes.c_double(float("nan"))
        failed = ctypes.c_bool(False)
        _lib.tempo_replanner_replan_stats(
            self._handle, ctypes.byref(completed), ctypes.byref(last), ctypes.byref(failed))
        import math
        return (completed.value, None if math.isnan(last.value) else last.value,
                bool(failed.value))

    def tracking_error_m(self, pose: "Pose2d", now_s: float) -> float:
        """distance (m) from ``pose``, a wpimath ``Pose2d``, to the reference
        pose at ``now_s``."""
        _wpilib_version.require()
        self._check_open()
        pose = as_pose(pose, "pose")
        c_pose = CPose2d(x_m=pose.x_m, y_m=pose.y_m, heading_rad=pose.heading_rad)
        return float(_lib.tempo_replanner_tracking_error(self._handle, c_pose, now_s))

    def sampled_rotation_headings(self, count: int) -> list[float]:
        """Sample the baked rotation heading profile (target_heading_rad, not the
        path tangent) at ``count`` evenly-spaced time points across the
        trajectory. Used by conformance tests to verify rotation keyframes flow
        through the ctypes ABI into the Rust core."""
        self._check_open()
        n = max(2, count)
        buf = (ctypes.c_double * n)()
        actual = _lib.tempo_replanner_sample_headings(
            self._handle, n, ctypes.cast(buf, ctypes.POINTER(ctypes.c_double))
        )
        if actual != n:
            raise TempoException(
                f"tempo_replanner_sample_headings returned {actual}, expected {n}"
            )
        return [buf[i] for i in range(n)]

    def has_reactive_rotation(self) -> bool:
        """True if this replanner carries reactive rotation targets."""
        return self._reactive_eval is not None

    def target_pose(self, now_s: float) -> "Optional[Pose2d]":
        """the time-indexed reference pose the follower is tracking right now (where the robot is
        expected to be along the planned trajectory), a wpimath ``Pose2d``, or
        ``None`` if unavailable."""
        _wpilib_version.require()
        self._check_open()
        target = CTargetState()
        if _lib.tempo_replanner_target_state(self._handle, now_s, ctypes.byref(target)):
            return out_pose(_Pose(target.x_m, target.y_m, target.heading_rad))
        return None

    def planned_poses(self, count: int) -> "list[Pose2d]":
        """sample the planned trajectory for visualization as wpimath
        ``Pose2d`` values; count is clamped to [2, 65,536]."""
        _wpilib_version.require()
        self._check_open()
        n = min(_POSE_SAMPLE_CAP, operator.index(max(2, count)))
        buf = (ctypes.c_double * (n * 3))()
        actual = _lib.tempo_replanner_planned_poses(
            self._handle, n, ctypes.cast(buf, ctypes.POINTER(ctypes.c_double))
        )
        out: list[_Pose] = []
        for i in range(actual):
            out.append(_Pose(buf[i * 3], buf[i * 3 + 1], buf[i * 3 + 2]))
        return out_poses(out)

    def via_points_passed(self, now_s: float) -> int:
        """how many via points the plan has crossed (monotonic across replans)."""
        self._check_open()
        return int(_lib.tempo_replanner_vias_passed(self._handle, now_s))

    @property
    def rotation(self) -> HeadingSpec:
        return self._rotation

    @property
    def follow_mode(self):
        return self._follow_mode

    def close(self) -> None:
        if self._handle:
            _lib.tempo_replanner_free(self._handle)
            self._handle = 0
        if hasattr(self, "_control_session"):
            self._control_session.end(True)

    def __enter__(self) -> "Replanner":
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()

    def _check_open(self) -> None:
        if not self._handle:
            raise TempoException("Replanner has been closed")


    def _leg_distance_fraction(self, pose: _Pose, now_s: float) -> float:
        """The fraction of this drive's path distance the robot at ``pose``
        has covered, 0 leaving the previous waypoint and 1 arriving, measured
        along the active plan from the robot's foot point. After a replan it
        reads against the new plan and keeps the distance already covered.
        NaN when the core cannot read it."""
        self._check_open()
        return _lib.tempo_replanner_leg_distance_fraction_v1(
            self._handle, pose.x_m, pose.y_m, now_s)

    def _planned_heading_rad(self, now_s: float) -> float:
        """the plan's own heading at ``now_s``, without any override; NaN when
        the plan has no reference then."""
        target = CTargetState()
        if _lib.tempo_replanner_target_state(self._handle, now_s, ctypes.byref(target)):
            return target.heading_rad
        return math.nan

    def _aim_turn_limit(self, now_s: float):
        """Angular request limits before joint wheel desaturation:
        ``(rate rad/s, acceleration rad/s^2)``,
        or None when the core gives none."""
        self._check_open()
        out = self._aim_limit
        if not _fast.tempo_replanner_aim_turn_limit_v1(self._handle, now_s, out):
            return None
        return out[0], out[1]

    def _compute_heading_override(self, pose: _Pose, now_s: float) -> float:
        """resolve the per-tick heading override.

        returns NaN when there is no reactive rotation target armed, the
        deterministic heading baked into the trajectory applies. When a reactive
        target is armed, returns its resolved heading (the native follower then
        applies it as a hard override for this tick).
        """
        if self._reactive_eval is None:
            return math.nan
        return self._reactive_eval.override_rad(pose, now_s)


def _ending(end_heading: Any, start_heading_rad: float) -> HeadingSpec:
    """the profile of a drive with no leg to carry rotation targets: arrive at
    ``end_heading``, or hold the start heading when it is ``None``."""
    if end_heading is None:
        return HeadingSpec.hold(start_heading_rad)
    if hasattr(end_heading, "radians"):
        return HeadingSpec.to_angle(start_heading_rad, float(end_heading.radians()))
    if isinstance(end_heading, bool) or not isinstance(end_heading, (int, float)):
        raise TypeError(
            "the end heading is a float in radians, a Rotation2d or None;"
            f" got {type(end_heading)}")
    return HeadingSpec.to_angle(start_heading_rad, float(end_heading))


def _is_plain_circular_footprint(vertices: Sequence[_Point], radius_m: float) -> bool:
    if len(vertices) != 32 or not math.isfinite(radius_m) or radius_m <= 0.0:
        return False
    return all(abs(math.hypot(p.x_m, p.y_m) - radius_m) <= 1e-9 for p in vertices)
