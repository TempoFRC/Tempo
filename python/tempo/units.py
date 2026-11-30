"""Unit-explicit distance factories (the distance analog of the angles and rates
helpers). Each returns meters, so call sites read ``inches(6)`` / ``meters(0.5)``
instead of a bare number."""

_M_PER_IN = 0.0254
_M_PER_FT = 0.3048


def meters(m: float) -> float:
    """a distance in meters (identity).

    :param m: the distance, in meters

    :returns: the distance, in meters
    """
    return float(m)


def inches(inch: float) -> float:
    """a distance given in inches, returned in meters.

    :param inch: the distance, in inches

    :returns: the distance, in meters
    """
    return inch * _M_PER_IN


def feet(ft: float) -> float:
    """a distance given in feet, returned in meters.

    :param ft: the distance, in feet

    :returns: the distance, in meters
    """
    return ft * _M_PER_FT
