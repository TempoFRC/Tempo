"""
Route serialization for the core auto sequencer. A frozen route goes to the
core once as its authored route (``tempo.authored-route/v1``, :func:`authored`)
and the robot config once as its route config (``tempo.route-config/v1``,
``_route_config``); the core resolves each leg's Speed level, the angular caps,
the configured track width and the terrain caps itself, and gives back the
``tempo.sequencing-route/v1`` text the pair resolves to (:func:`serialize`).
Command objects never cross: hooks are carried as placeholder labels and fire
back as ``(segment, kind, index)`` references the host resolves against its
own ``SegmentSpec`` lists.

a route it cannot express raises. The single ``None`` return means "ask again
later" (see :func:`serialize`).
"""

from __future__ import annotations

import json
import math
from typing import Any, List, Optional, Sequence

from .replan_mode import ReplanMode
from ._aim import Aim
from .avoid_zone import AvoidZone
from .control_law import Control
from .junction import Junction
from .keep_in import KeepIn
from .tempo_facade import Tempo


def serialize(
    start_pose: Any,
    origin_alliance: Any,
    segments: List[Any],
    avoid_zone_mask: int,
    custom_avoid_zones: List[Any],
    preplan_ahead: int,
    replay: bool = False,
    planning: Optional[dict] = None,
    start_bias: Any = None,
    levels: Sequence[Any] = (),
) -> Optional[str]:
    """the serialized route (``tempo.sequencing-route/v1``) the core resolves
    these legs to under the active config, or ``None`` when
    ``Tempo.configure(...)`` has not run yet. ``levels`` holds each leg's
    Speed level, or ``None`` for a leg that keeps its own limits; a leg past
    its end keeps its own. With ``replay`` the core runtime makes each plan in
    the tick that needs it (``config.planningMode``); ``planning`` adds the
    planning keys it holds to ``config`` (``planningMode``, ``planWaitS``).
    ``start_bias``, a :class:`Bias` or ``None``, is written as ``startBias``.

    ``None`` is the one deferrable case: a ``TempoAuto`` built before the robot
    configured itself cannot read the pack or the config, and by the first tick
    it can, so the caller retries then. Every other problem is a property of the
    route itself and raises.
    """
    if not Tempo.is_ready():
        return None
    from . import _route_config
    config = _route_config.config_handle(Tempo.config())
    require_crossings_in_pack(segments)
    route = _route_config.read_route(authored(
        start_pose, origin_alliance, segments, levels, avoid_zone_mask,
        custom_avoid_zones, preplan_ahead, start_bias))
    keys = dict(planning or {})
    if replay:
        keys.setdefault("planningMode", "replay")
    return with_planning(route.text(config, Tempo.pack()), keys)


def with_planning(text: str, planning: Optional[dict]) -> str:
    """``text``, a serialized route, with ``planning``'s keys in its
    ``config`` block, as a runtime built with them plans."""
    if not planning:
        return text
    route = json.loads(text)
    route["config"].update(planning)
    return json.dumps(route)


def require_crossings_in_pack(segments: Sequence[Any]) -> None:
    """refuse a crossing whose terrain the active game pack does not have."""
    from .types import TempoException
    from .terrain import _crossing_parts

    pack = None
    for spec in segments:
        for crossing in spec.crossings:
            if pack is None:
                pack = Tempo.pack()
            terrain_id = _crossing_parts(crossing)[0]
            # Unreachable through Composer.cross(), which resolves the id against the
            # loaded pack while the route is being authored, and again at freeze for a
            # route authored before Tempo.configure(...) ran. Kept as a backstop for a
            # SegmentSpec built by other means, which would otherwise reach the core
            # with an id nothing can resolve.
            if pack._terrain_index(terrain_id) < 0:
                raise TempoException(
                    f"crossing terrain '{terrain_id}' is not in the loaded game pack;"
                    " check the id against the pack's [[terrain]] ids")


def authored(
    start_pose: Any,
    origin_alliance: Any,
    segments: Sequence[Any],
    levels: Sequence[Any],
    avoid_zone_mask: int,
    custom_avoid_zones: Sequence[Any],
    preplan_ahead: int,
    start_bias: Any = None,
    start_from_live: bool = False,
) -> str:
    """the authored route (``tempo.authored-route/v1``): the route with no
    config in it. A leg at a Speed level names the level, a differential leg
    with no track width of its own and each crossing's speed cap are left to
    the config the core resolves it under. ``start_from_live`` marks a route
    with no start pose of its own, started from the robot's pose
    (``startFromLive``): the core holds back the advice on the first plan's
    corner, which reads that start, until the route's first tick."""
    document = _document(start_pose, origin_alliance, segments, avoid_zone_mask,
                         custom_avoid_zones, start_bias, segment_levels=levels,
                         preplan_ahead=preplan_ahead)
    if start_from_live:
        document["startFromLive"] = True
    return json.dumps(document)


def route_settings_block(cfg: Any) -> dict:
    """a serialized route's ``config`` block for ``cfg`` without the keys a
    route or a runtime owns (``preplanAhead``, ``planningMode``, ``planWaitS``)
    and the angular caps the core derives (``maxAngularVelocityRadS``,
    ``outputAngularAccelerationRadS2``)."""
    config: dict = {
        "robotRadiusM": cfg.robot_radius_m,
        "obstacleMarginM": cfg.obstacle_margin_m,
        "gains": [
            cfg.gains.kp_xy, cfg.gains.ki_xy, cfg.gains.kd_xy,
            cfg.gains.kp_theta, cfg.gains.ki_theta, cfg.gains.kd_theta,
        ],
        "replan": _replan_obj(cfg.replan_settings),
        "translationTolM": cfg.default_translation_tolerance_m,
        "rotationTolRad": cfg.default_rotation_tolerance_rad,
        "followerLatencyS": cfg.follower_latency_s,
    }
    if cfg.follower_latency_estimated:
        config["followerLatencyEstimated"] = True
    if cfg.follower_latency_calibrated:
        config["followerLatencyCalibrated"] = True
    if math.isfinite(cfg.max_angular_acceleration_radps2) and cfg.max_angular_acceleration_radps2 > 0.0:
        config["maxAngularAccelerationRadS2"] = cfg.max_angular_acceleration_radps2
    footprint = list(cfg.resolved_footprint()._vertices)
    if footprint:
        config["footprint"] = [[p.x_m, p.y_m] for p in footprint]
        config["footprintPlainCircle"] = _is_plain_circle(
            footprint, cfg.robot_radius_m)
    mecanum = cfg.mecanum
    if mecanum is not None:
        # without wheel offsets the core takes the turning radius from the footprint.
        config["mecanum"] = {"strafeEfficiency": mecanum.strafe_efficiency,
                             "mecanumMargin": mecanum.mecanum_margin}
        if mecanum.wheel_offsets is not None:
            config["mecanum"]["turnRadiusM"] = mecanum.turn_radius_m()
    return config


def _document(start_pose: Any, origin_alliance: Any, segments: Sequence[Any],
              avoid_zone_mask: int, custom_avoid_zones: Sequence[Any], start_bias: Any,
              segment_levels: Sequence[Any], preplan_ahead: int) -> dict:
    """the authored route as JSON, each leg at its Speed level in
    ``segment_levels`` (None for a leg with limits of its own)."""
    out: dict = {
        "schema": "tempo.authored-route/v1",
        "route": "runtime",
        "startPose": [start_pose.x_m, start_pose.y_m, start_pose.heading_rad],
    }
    if start_bias is not None:
        out["startBias"] = list(start_bias.vector())
    out["originAlliance"] = origin_alliance.name
    out["preplanAhead"] = preplan_ahead
    out["language"] = "python"
    out["avoidZoneMask"] = str(avoid_zone_mask & 0xFFFFFFFFFFFFFFFF)

    if custom_avoid_zones:
        # Rectangles (squares folded in) first, then circles, the
        # wrapper's packing order, so custom-obstacle ids line up.
        rects = []
        circles = []
        for zone in custom_avoid_zones:
            if isinstance(zone, AvoidZone.Rectangle):
                rects.append(_rect(zone.min_x_m, zone.min_y_m,
                                   zone.max_x_m, zone.max_y_m))
            elif isinstance(zone, AvoidZone.Square):
                half = zone.side_length_m / 2.0
                rects.append(_rect(
                    zone.center_x_m - half, zone.center_y_m - half,
                    zone.center_x_m + half, zone.center_y_m + half))
            else:
                circles.append({
                    "centerX": zone.center_x_m,
                    "centerY": zone.center_y_m,
                    "radiusM": zone.radius_m,
                })
        if rects:
            out["customAvoidRects"] = rects
        if circles:
            out["customAvoidCircles"] = circles

    segs = []
    slots: list = []
    for index, spec in enumerate(segments):
        level = segment_levels[index] if index < len(segment_levels) else None
        segs.append(_serialize_segment(spec, slots, level=level))
    out["segments"] = segs
    return out


def _serialize_segment(spec: Any, slots: Optional[list] = None, level: Any = None) -> dict:
    """one authored leg: a leg at Speed ``level`` names the level, and a
    differential leg with no track width of its own and each crossing's cap
    are left to the config the core resolves it under."""
    if slots is None:
        slots = []
    from .terrain import _crossing_parts

    follow = spec.follow_mode
    # standard control resolves against the configured drivetrain
    base = follow.resolved_base
    track_m = follow.track_m

    if spec.target_supplier is not None:
        raise RuntimeError(
            "[Tempo] a target a supplier names is read as the route's command starts;"
            " this route was serialized before then, which is a Tempo bug")
    seg: dict = {"target": [spec.target.x_m, spec.target.y_m]}
    seg.update({
        "constraints": [
            spec.constraints.max_velocity_mps,
            spec.constraints.max_acceleration_mps2,
            spec.constraints.max_centripetal_mps2,
            spec.constraints.start_velocity_mps,
            spec.constraints.end_velocity_mps,
            spec.constraints.max_steer_rate_radps,
        ],
        "rotation": {
            "startHeadingRad": spec.rotation.start_heading_rad,
            "faceTravel": spec.rotation.face_travel,
            **({"freeHeading": True} if spec.rotation.free_heading else {}),
            "keyframes": [
                [k.at_fraction, k.angle_rad, k.max_turn_rate_rad_s]
                for k in spec.rotation.keyframes
            ],
        },
    })
    if level is not None:
        from .speed import Speed
        seg["constraints"] = {"level": list(Speed).index(level)}
    elif spec.constraints.max_angular_velocity_rad_s != 0.0 or spec.constraints.max_angular_acceleration_rad_s2 != 0.0:
        seg["constraints"].extend((spec.constraints.max_angular_velocity_rad_s,
                                   spec.constraints.max_angular_acceleration_rad_s2))
    if spec.rotation.rotation_locks:
        seg["rotationLocks"] = [
            {"at": marker.at_fraction, "kind": "key" if marker.key else "lock"}
            for marker in spec.rotation.rotation_locks
        ]
    if spec.bias is not None:
        seg["bias"] = list(spec.bias.vector())
    if spec.timeout_s is not None:
        seg["timeoutS"] = spec.timeout_s
    if spec.fail_case_timeout_s is not None:
        seg["failCaseTimeoutS"] = spec.fail_case_timeout_s
    if spec.fail_case_fallback is not None:
        seg["failCaseLabel"] = "failCase"
    if spec.translation_tolerance_m is not None:
        seg["translationToleranceM"] = spec.translation_tolerance_m
    if spec.rotation_tolerance_rad is not None:
        seg["rotationToleranceRad"] = spec.rotation_tolerance_rad
    if spec.arrive_with is not None:
        seg["arriveWith"] = ({} if spec.arrive_with_fraction is None
                             else {"atFraction": spec.arrive_with_fraction})
    seg["runBefore"] = [f"b{i}" for i in range(len(spec.run_before))]
    seg["runDuring"] = [f"d{i}" for i in range(len(spec.run_during))]
    seg["runAfter"] = [f"a{i}" for i in range(len(spec.run_after))]

    triggers = []
    for i, t in enumerate(spec.timed_triggers):
        tr: dict = {
            "label": f"t{i}",
            "value": t.value,
            "mode": t.mode.name,
            "declarationId": t.declaration_id,
        }
        if t.end_fraction is not None:
            tr["endFraction"] = t.end_fraction
        if t.condition is not None and t.condition.is_tree:
            tr["conditionKind"] = "TREE"
            tr["tree"] = t.condition.tree(slots)
            tr["routeWide"] = t.condition.route_wide_tree
            tr["level"] = t.condition.is_while
            if t.condition.resumes:
                tr["resume"] = True
                tr["resumeSlot"] = t.condition.resume_slot(slots)
        elif t.condition is not None:
            tr["conditionKind"] = t.condition.wire_kind
            event = t.condition.event_name
            if event is not None:
                tr["conditionName"] = event
        triggers.append(tr)
    seg["triggers"] = triggers

    junction = spec.junction_from_previous
    if junction is not None:
        if isinstance(junction, Junction.Smooth):
            seg["junction"] = {"type": "smooth",
                               "fraction": junction.velocity_fraction}
        elif isinstance(junction, Junction.Wait):
            seg["junction"] = {"type": "wait", "durationS": junction.duration_s}
        else:
            seg["junction"] = {"type": "stop"}

    if spec.keep_in:
        regions = []
        for k in spec.keep_in:
            if isinstance(k, KeepIn.Rectangle):
                regions.append({
                    "type": "rect",
                    "minX": k.min_x_m, "minY": k.min_y_m,
                    "maxX": k.max_x_m, "maxY": k.max_y_m,
                })
            else:
                regions.append({
                    "type": "circle",
                    "centerX": k.center_x_m, "centerY": k.center_y_m,
                    "radiusM": k.radius_m,
                })
        seg["keepIn"] = regions

    if spec.follower_gains is not None:
        sg = spec.follower_gains
        seg["gains"] = [sg.kp_xy, sg.ki_xy, sg.kd_xy,
                        sg.kp_theta, sg.ki_theta, sg.kd_theta]
    if spec.replan_settings is not None:
        seg["replan"] = _replan_obj(spec.replan_settings)
    if not spec.extension.is_none:
        e = spec.extension
        seg["extension"] = [e.front_m, e.back_m, e.left_m, e.right_m]
    if spec.crossings:
        crossings = []
        for crossing in spec.crossings:
            terrain_id, allowance_m, target, heading = _crossing_parts(crossing)
            cr: dict = {"id": terrain_id, "allowanceM": float(allowance_m)}
            if target is not None:
                cr["target"] = {"xM": target.x_m, "yM": target.y_m}
                if heading is not None:
                    cr["target"]["headingRad"] = heading
            crossings.append(cr)
        seg["crossings"] = crossings
    if spec.aims:
        seg["aims"] = _aims_obj(spec.aims, slots)
    if follow._has_hook:
        # Hook pacing may differ from the planned trajectory: the core skips
        # clock completion and never merges hook-paced legs. The hook itself
        # runs host-side on the core's suggested command.
        seg["hookPaced"] = True

    seg["hasUntil"] = spec.until is not None
    seg["followBase"] = base.name
    seg["followScalar"] = follow.scalar
    # a leg with no width of its own takes the configured one; any other
    # width, one that is not a number included, is the leg's
    if base is Control.Base.DIFFERENTIAL and not track_m <= 0.0:
        seg["followTrackM"] = track_m
    seg["curveStyle"] = spec.curve_style.name if spec.curve_style is not None else "SMOOTH"
    return seg


def _aims_obj(aims: List[Aim], slots: Optional[list] = None) -> list:
    """Aims lowered to their serializable half: fixed targets authored-frame
    (the core mirrors them on flipped runs); supplier kinds carry only their
    kind, values arrive per tick. Fixed poses fold to points. A tree's when
    leaves take their slots from ``slots``."""
    if slots is None:
        slots = []
    out = []
    for a in aims:
        j: dict = {}
        if a.kind is Aim.Kind.HEADING:
            j["kind"] = "HEADING"
            j["angleRad"] = a.heading_rad
        elif a.kind is Aim.Kind.SUPPLIED_HEADING:
            j["kind"] = "SUPPLIED_HEADING"
        elif a.kind is Aim.Kind.TOWARD_POINT:
            j["kind"] = "TOWARD_POINT"
            j["x"] = a.point.x_m
            j["y"] = a.point.y_m
        elif a.kind is Aim.Kind.TOWARD_POSE:
            j["kind"] = "TOWARD_POINT"
            j["x"] = a.pose.x_m
            j["y"] = a.pose.y_m
        elif a.kind is Aim.Kind.SUPPLIED:
            j["kind"] = "SUPPLIED"
        else:
            j["kind"] = "TOWARD_SUPPLIER"
        if a.at_fraction is not None:
            j["atFraction"] = a.at_fraction
        if a.until_fraction is not None:
            j["untilFraction"] = a.until_fraction
        if a.condition is not None:
            j["conditionKind"] = a.condition.wire_kind
            if a.condition.is_tree:
                j["tree"] = a.condition.tree(slots)
            event = a.condition.event_name
            if event is not None:
                j["conditionName"] = event
        if a.turn_rate_rad_s is not None:
            j["turnRateRadS"] = a.turn_rate_rad_s
        out.append(j)
    return out


def _replan_obj(rs: Any) -> dict:
    out = {
        "enabled": rs.enabled,
        "trackingErrorThresholdM": rs.tracking_error_threshold_m,
        "minIntervalS": rs.min_interval_s,
        "blendDurationS": rs.blend_duration_s,
        "asyncReplan": rs.async_replan,
    }
    # the core reads a missing mode as REJOIN_PATH; leaving the default out
    # keeps the recorded routes in tests/fixtures/sequencing byte for byte
    if rs.mode is not ReplanMode.REJOIN_PATH:
        out["mode"] = rs.mode.name
    return out


def _rect(min_x: float, min_y: float, max_x: float, max_y: float) -> dict:
    return {"minX": min_x, "minY": min_y, "maxX": max_x, "maxY": max_y}


def _is_plain_circle(vertices: list, radius_m: float) -> bool:
    if len(vertices) != 32 or not math.isfinite(radius_m) or radius_m <= 0.0:
        return False
    return all(
        abs(math.hypot(p.x_m, p.y_m) - radius_m) <= 1e-9 for p in vertices)
