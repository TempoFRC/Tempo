""":class:`~tempo.config.ModuleConfigs` presets for common FRC swerve modules.

Each preset takes the drive motor, the stator current limit and, optionally, the
supply current limit. Wheel radius and gear
ratio are the vendor's published values, to the two decimals the vendor prints.
The default grip is the :class:`~tempo.wheel_tread.WheelTread` value for the
wheel the vendor lists first for that module; a module with no named tread
defaults to a COF of 1.0, which is an assumption.
Maximum speed is estimated from the geared motor's free speed::

    from wpimath.system.plant import DCMotor
    module = SwerveModules.SDS.MK4i(
        SwerveModules.SdsMk4iGear.L2, DCMotor.krakenX60FOC(1), 60.0)

Change a preset with ``.tread(...)``, ``.cof(...)``, ``.wheel_radius(...)`` and
``.top_speed(...)`` to match the installed wheel and measured performance.

Derived constraints require these values to match the robot's hardware revision.
"""

from __future__ import annotations

import enum
from typing import Optional

from .config import ModuleConfigs
from .wheel_tread import WheelTread

# the factory names carry the vendors' own product capitalization (MK4i,
# SwerveX2s, MaxSwerve), which is what the `noqa: N802` markers below waive.

_SDS_FOUR_IN_WHEEL_RADIUS_M = 0.0508
_THRIFTY_WHEEL_RADIUS_M = 0.0508
_WCP_FOUR_IN_WHEEL_RADIUS_M = 0.0508
_WCP_THREE_AND_HALF_IN_WHEEL_RADIUS_M = 0.04445
_WCP_THREE_IN_WHEEL_RADIUS_M = 0.0381
_MAXSWERVE_WHEEL_RADIUS_M = 0.0381
_UNMEASURED_WHEEL_COF = 1.0


def _module(wheel_radius_m: float, wheel_cof: float, drive_ratio: float, motor,
            stator_limit: float, supply_limit: Optional[float]) -> ModuleConfigs:
    if callable(stator_limit) or callable(supply_limit):
        raise TypeError("[Tempo] a preset's current limits are numbers; give a tunable limit to"
                        " .stator_current_limit(...) or .supply_current_limit(...)")
    module = (ModuleConfigs().wheel_radius(wheel_radius_m).cof(wheel_cof).ratio(drive_ratio)
              .motor(motor).stator_current_limit(stator_limit))
    if supply_limit is not None:
        module.supply_current_limit(supply_limit)
    return module


class SwerveModules:
    """Module presets, such as ``SwerveModules.SDS.MK4i(gear, motor, 60)`` or, with a supply
    current limit, ``SwerveModules.SDS.MK4i(gear, motor, 60, 40)``."""

    class SdsMk4Gear(enum.Enum):
        """Drive gear ratios for the SDS MK4 swerve module."""
        #: 8.14:1.
        L1 = 8.14
        #: 6.75:1.
        L2 = 6.75
        #: 6.12:1.
        L3 = 6.12
        #: 5.14:1.
        L4 = 5.14

    class SdsMk4iGear(enum.Enum):
        """Drive gear ratios for the SDS MK4i swerve module.

        The plus ratios are the L ratios with the 16T Drive Pinion Adapter Kit fitted in
        place of the 14T pinion.
        """
        #: 8.14:1.
        L1 = 8.14
        #: 6.75:1.
        L2 = 6.75
        #: 6.12:1.
        L3 = 6.12
        #: 7.13:1, with the 16T drive pinion adapter kit.
        L1_PLUS = 7.13
        #: 5.90:1, with the 16T drive pinion adapter kit.
        L2_PLUS = 5.90
        #: 5.36:1, with the 16T drive pinion adapter kit.
        L3_PLUS = 5.36

    class SdsMk4nGear(enum.Enum):
        """Drive gear ratios for the SDS MK4n swerve module."""
        #: 7.13:1.
        L1_PLUS = 7.13
        #: 5.90:1.
        L2_PLUS = 5.90
        #: 5.36:1.
        L3_PLUS = 5.36

    class SdsMk4cGear(enum.Enum):
        """Drive gear ratios for the SDS MK4c swerve module."""
        #: 7.13:1.
        L1_PLUS = 7.13
        #: 5.90:1.
        L2_PLUS = 5.90
        #: 5.36:1.
        L3_PLUS = 5.36

    class SdsMk5Gear(enum.Enum):
        """Drive gear ratios for SDS MK5-family swerve modules."""
        #: 7.03:1, 12T pinion.
        R1 = 7.03
        #: 6.03:1, 14T pinion.
        R2 = 6.03
        #: 5.27:1, 16T pinion.
        R3 = 5.27

    class ThriftySwerveGear(enum.Enum):
        """Drive gear ratios for the Thrifty Swerve module.

        Each is named by its motor pinion and second-stage gear: T12_18 is the 12T
        pinion with the 18T gear.
        """
        #: 6.75:1.
        T12_18 = 6.75
        #: 6.23:1.
        T13_18 = 6.23
        #: 5.79:1.
        T14_18 = 5.79
        #: 6.00:1.
        T12_16 = 6.00
        #: 5.54:1.
        T13_16 = 5.54
        #: 5.14:1.
        T14_16 = 5.14

    class WcpSwerveXGear(enum.Enum):
        """Drive gear ratios for the WCP Swerve X module."""
        #: 7.85:1.
        X1_10T = 7.85
        #: 7.13:1.
        X1_11T = 7.13
        #: 6.54:1.
        X1_12T = 6.54
        #: 6.56:1.
        X2_10T = 6.56
        #: 5.96:1.
        X2_11T = 5.96
        #: 5.46:1.
        X2_12T = 5.46
        #: 5.14:1.
        X3_12T = 5.14
        #: 4.75:1.
        X3_13T = 4.75
        #: 4.41:1.
        X3_14T = 4.41

    class WcpSwerveXFlippedGear(enum.Enum):
        """Drive gear ratios for the WCP Swerve X module in its flipped, gear-driven configuration."""
        #: 8.10:1.
        X1_10T = 8.10
        #: 7.36:1.
        X1_11T = 7.36
        #: 6.75:1.
        X1_12T = 6.75
        #: 6.72:1.
        X2_10T = 6.72
        #: 6.11:1.
        X2_11T = 6.11
        #: 5.60:1.
        X2_12T = 5.60
        #: 5.51:1.
        X3_10T = 5.51
        #: 5.01:1.
        X3_11T = 5.01
        #: 4.59:1.
        X3_12T = 4.59

    class WcpSwerveXFlippedBeltGear(enum.Enum):
        """Drive gear ratios for the WCP Swerve X module in its flipped, belt-driven configuration.

        WCP names these belt kits by their ratio.
        """
        #: 7.80:1.
        RATIO_7_80 = 7.80
        #: 6.55:1.
        RATIO_6_55 = 6.55
        #: 5.50:1.
        RATIO_5_50 = 5.50

    class WcpSwerveX2Gear(enum.Enum):
        """Drive gear ratios for the WCP Swerve X2 module."""
        #: 7.67:1.
        X1_10T = 7.67
        #: 6.98:1.
        X1_11T = 6.98
        #: 6.39:1.
        X1_12T = 6.39
        #: 6.82:1.
        X2_10T = 6.82
        #: 6.20:1.
        X2_11T = 6.20
        #: 5.68:1.
        X2_12T = 5.68
        #: 6.48:1.
        X3_10T = 6.48
        #: 5.89:1.
        X3_11T = 5.89
        #: 5.40:1.
        X3_12T = 5.40
        #: 5.67:1.
        X4_10T = 5.67
        #: 5.15:1.
        X4_11T = 5.15
        #: 4.73:1.
        X4_12T = 4.73

    class WcpSwerveX2sGear(enum.Enum):
        """Drive gear ratios for the WCP Swerve X2S module."""
        #: 6.00:1.
        X1_15T = 6.00
        #: 5.63:1.
        X1_16T = 5.63
        #: 5.29:1.
        X1_17T = 5.29
        #: 4.94:1.
        X2_17T = 4.94
        #: 4.67:1.
        X2_18T = 4.67
        #: 4.42:1.
        X2_19T = 4.42
        #: 4.11:1.
        X3_19T = 4.11
        #: 3.90:1.
        X3_20T = 3.90
        #: 3.71:1.
        X3_21T = 3.71

    class WcpSwerveXsGear(enum.Enum):
        """Drive gear ratios for the WCP Swerve XS module."""
        #: 6.00:1.
        X1_12T = 6.00
        #: 5.54:1.
        X1_13T = 5.54
        #: 5.14:1.
        X1_14T = 5.14
        #: 4.71:1.
        X2_14T = 4.71
        #: 4.40:1.
        X2_15T = 4.40
        #: 4.13:1.
        X2_16T = 4.13

    class RevMaxSwerveGear(enum.Enum):
        """Drive gear ratios for the REV MAXSwerve module.

        The names are REV's, except that REV calls MID 'Medium'. LOW, MID and HIGH come
        in the base kit; the extra-high ratios need the Gear Ratio Upgrade Kit. A Kraken
        X60 or NEO 2.0 fits through the 15T Spline Input Kit, whose 14T pinion gives
        HIGH, EXTRA_HIGH_1 and EXTRA_HIGH_2 only.
        """
        #: 5.50:1, 12T pinion, 22T spur gear.
        LOW = 5.50
        #: 5.08:1, 13T pinion, 22T spur gear.
        MID = 5.08
        #: 4.71:1, 14T pinion, 22T spur gear.
        HIGH = 4.71
        #: 4.50:1, 14T pinion, 21T spur gear.
        EXTRA_HIGH_1 = 4.50
        #: 4.29:1, 14T pinion, 20T spur gear.
        EXTRA_HIGH_2 = 4.29
        #: 4.00:1, 15T pinion, 20T spur gear.
        EXTRA_HIGH_3 = 4.00
        #: 3.75:1, 16T pinion, 20T spur gear.
        EXTRA_HIGH_4 = 3.75
        #: 3.56:1, 16T pinion, 19T spur gear.
        EXTRA_HIGH_5 = 3.56

    class SDS:
        """Swerve Drive Specialties."""

        @staticmethod
        def MK4(gear: "SwerveModules.SdsMk4Gear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """SDS MK4: 4 in wheel. The default grip is the Colson wheel's
            (``WheelTread.COLSON``, 0.899), the wheel option SDS lists first; the billet
            wheel with neoprene tread grips differently.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_SDS_FOUR_IN_WHEEL_RADIUS_M, WheelTread.COLSON.cof(),
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def MK4i(gear: "SwerveModules.SdsMk4iGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """SDS MK4i: 4 in wheel. The default grip is the Colson wheel's
            (``WheelTread.COLSON``, 0.899), the wheel option SDS lists first; the billet
            wheel with neoprene tread grips differently.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_SDS_FOUR_IN_WHEEL_RADIUS_M, WheelTread.COLSON.cof(),
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def MK4c(gear: "SwerveModules.SdsMk4cGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """SDS MK4c: 4 in wheel. The default grip is the Colson wheel's
            (``WheelTread.COLSON``, 0.899), the wheel option SDS lists first; the billet
            wheel with neoprene tread grips differently.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_SDS_FOUR_IN_WHEEL_RADIUS_M, WheelTread.COLSON.cof(),
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def MK4n(gear: "SwerveModules.SdsMk4nGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """SDS MK4n: 4 in wheel. The default grip is the Colson wheel's
            (``WheelTread.COLSON``, 0.899), the wheel option SDS lists first; the billet
            wheel with neoprene tread grips differently.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_SDS_FOUR_IN_WHEEL_RADIUS_M, WheelTread.COLSON.cof(),
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def MK5i(gear: "SwerveModules.SdsMk5Gear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """SDS MK5i: 4 in wheel. The default grip is the molded Spike Grip wheel's
            (``WheelTread.SPIKE_GRIP``, 1.6), the wheel option SDS lists first.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_SDS_FOUR_IN_WHEEL_RADIUS_M, WheelTread.SPIKE_GRIP.cof(),
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def MK5n(gear: "SwerveModules.SdsMk5Gear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """SDS MK5n: 4 in wheel. The default grip is the molded Spike Grip wheel's
            (``WheelTread.SPIKE_GRIP``, 1.6), the wheel option SDS lists first.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_SDS_FOUR_IN_WHEEL_RADIUS_M, WheelTread.SPIKE_GRIP.cof(),
                           gear.value, motor, stator_limit, supply_limit)

    class WCP:
        """WestCoast Products."""

        @staticmethod
        def SwerveX(gear: "SwerveModules.WcpSwerveXGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """WCP Swerve X: 4 in wheel. The default COF of 1.0 is an assumption with no
            measurement behind it; state the installed tread or COF.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_WCP_FOUR_IN_WHEEL_RADIUS_M, _UNMEASURED_WHEEL_COF,
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def SwerveXFlipped(gear: "SwerveModules.WcpSwerveXFlippedGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """WCP Swerve X, flipped with gears below: 4 in wheel. The default COF of 1.0 is an
            assumption with no measurement behind it; state the installed tread or COF.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_WCP_FOUR_IN_WHEEL_RADIUS_M, _UNMEASURED_WHEEL_COF,
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def SwerveXFlippedBelt(gear: "SwerveModules.WcpSwerveXFlippedBeltGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """WCP Swerve X, flipped with belts: 4 in wheel. The default COF of 1.0 is an
            assumption with no measurement behind it; state the installed tread or COF.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_WCP_FOUR_IN_WHEEL_RADIUS_M, _UNMEASURED_WHEEL_COF,
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def SwerveX2(gear: "SwerveModules.WcpSwerveX2Gear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """WCP Swerve X2: 4 in wheel. The default COF of 1.0 is an assumption with no
            measurement behind it; state the installed tread or COF.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_WCP_FOUR_IN_WHEEL_RADIUS_M, _UNMEASURED_WHEEL_COF,
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def SwerveX2s(gear: "SwerveModules.WcpSwerveX2sGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """WCP Swerve X2S: 3.5 in wheel. The default COF of 1.0 is an assumption with no
            measurement behind it; state the installed tread or COF.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_WCP_THREE_AND_HALF_IN_WHEEL_RADIUS_M, _UNMEASURED_WHEEL_COF,
                           gear.value, motor, stator_limit, supply_limit)

        @staticmethod
        def SwerveXs(gear: "SwerveModules.WcpSwerveXsGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """WCP Swerve XS: 3 in wheel. The default COF of 1.0 is an assumption with no
            measurement behind it; state the installed tread or COF.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_WCP_THREE_IN_WHEEL_RADIUS_M, _UNMEASURED_WHEEL_COF,
                           gear.value, motor, stator_limit, supply_limit)

    class REV:
        """REV Robotics."""

        @staticmethod
        def MaxSwerve(gear: "SwerveModules.RevMaxSwerveGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """REV MAXSwerve: 3 in wheel. The default COF of 1.0 is an assumption with no
            measurement behind it; state the installed tread or COF.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_MAXSWERVE_WHEEL_RADIUS_M, _UNMEASURED_WHEEL_COF,
                           gear.value, motor, stator_limit, supply_limit)

    class TTB:
        """The Thrifty Bot."""

        @staticmethod
        def ThriftySwerve(gear: "SwerveModules.ThriftySwerveGear", motor, stator_limit: float,
                supply_limit: Optional[float] = None) -> ModuleConfigs:  # noqa: N802
            """Thrifty Swerve: 4 in wheel. The default COF of 1.0 is an assumption with no
            measurement behind it; state the installed tread or COF.

            :param gear: the module's drive gearing
            :param motor: one drive motor before reduction, such as ``DCMotor.krakenX60FOC(1)``
            :param stator_limit: stator current limit per drive motor, in amps
            :param supply_limit: supply current limit per drive motor, in amps, the same as
                ``.supply_current_limit(...)``. Defaults to none.

            :returns: the module config, with its top speed estimated from the motor's free speed
            """
            return _module(_THRIFTY_WHEEL_RADIUS_M, _UNMEASURED_WHEEL_COF,
                           gear.value, motor, stator_limit, supply_limit)
