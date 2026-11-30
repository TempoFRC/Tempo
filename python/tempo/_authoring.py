"""Core queries for configuration, freeze and Setlist joins."""

import math

from ._native import authoring_query
from .types import TempoException


def _numbers(value):
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, (list, tuple)):
        return [_numbers(item) for item in value]
    if isinstance(value, dict):
        return {key: _numbers(item) for key, item in value.items()}
    return value


def query(request, pack=None):
    request = _numbers(request)
    request["language"] = "python"
    # Coordinate strings preserve Python's numeric spelling across JSON parsing.
    def coordinates(value):
        return [str(item) for item in value] if value is not None else None

    if request["op"] == "bounds":
        request["point"] = coordinates(request["point"])
    elif request["op"] == "route":
        request["start"] = coordinates(request.get("start"))
        for leg in request["legs"]:
            leg["target"] = coordinates(leg.get("target"))
    elif request["op"] == "connector":
        request["startText"] = coordinates(request["start"])
    result = authoring_query(request, pack.handle() if pack is not None else None)
    for problem in result.get("problems", []) if isinstance(result, dict) else []:
        exception = {"state": RuntimeError, "argument": ValueError, "pack": TempoException,
                     "missing_start": ValueError, "empty_route": ValueError,
                     "missing_track_width": ValueError}
        raise exception[problem["code"]](problem["message"])
    return result


def legs(specs, requests=None):
    from .junction import Junction
    from .terrain import _crossing_parts

    out = []
    for index, spec in enumerate(specs):
        rotation = spec.rotation
        follow = spec.follow_mode
        junction = spec.junction_from_previous
        out.append({
            "rotation": {
                "startHeadingRad": rotation.start_heading_rad,
                "faceTravel": rotation.face_travel,
                "keyframes": [[key.at_fraction, key.angle_rad] for key in rotation.keyframes],
            },
            "rotationLocks": [{"kind": "key" if marker.key else "lock", "at": marker.at_fraction}
                              for marker in rotation.rotation_locks],
            "hasAim": bool(spec.aims),
            "suppliedTarget": spec.target_supplier is not None,
            "differential": follow is not None and follow._is_heading_coupled,
            "trackM": follow.track_m if follow is not None else 0,
            "arriveWith": spec.arrive_with is not None,
            "incomingSpeed": junction.velocity_fraction if isinstance(junction, Junction.Smooth) else 0,
            "waypointHeading": bool(rotation.keyframes),
            "rotationRequested": bool(requests and requests[index][0]),
            "aimRequested": bool(requests and requests[index][1]),
            "target": [spec.target.x_m, spec.target.y_m],
            "crossings": [_crossing_parts(crossing)[0] for crossing in spec.crossings],
        })
    return out


def validate(start, live, reset, specs, requests, start_bias=None):
    from .tempo_facade import Tempo

    ready = Tempo.is_ready()
    return query({
        "op": "route", "legs": legs(specs, requests),
        "start": [start.x_m, start.y_m] if start else None,
        "liveStart": live, "reset": reset,
        **({"startBias": list(start_bias.vector())} if start_bias is not None else {}),
        "trackM": Tempo.config().track_width_m if ready else 0,
        "radius": Tempo.config().resolved_footprint().circumradius_m if ready else 0,
    }, Tempo.pack() if ready else None)
