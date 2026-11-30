#!/usr/bin/env python3
"""Print the wpimath names of the RobotPy installed in the running interpreter.

The editor's Python generator is checked against these names
(src/test/robotpy2027Names.json). To record a release, install it in a fresh
venv and run this script with that venv's python:

    python3 -m venv venv && venv/bin/python -m pip install "robotpy[commands2]==2027.0.0a8"
    venv/bin/python scripts/record-robotpy-names.py

The output is one entry of the fixture's "releases" object.
"""
import importlib
import importlib.metadata
import json

MODULES = ["wpimath", "wpimath.geometry", "wpimath.kinematics", "wpimath.system.plant", "wpilib", "commands2"]
CLASSES = ["Pose2d", "Rotation2d", "Translation2d", "DCMotor", "ChassisVelocities"]


def importable(name):
    try:
        importlib.import_module(name)
        return True
    except ImportError:
        return False


def public(owner):
    return sorted(name for name in dir(owner) if not name.startswith("_"))


wpimath = importlib.import_module("wpimath")
print(json.dumps({
    importlib.metadata.version("robotpy-wpimath"): {
        "modules": [name for name in MODULES if importable(name)],
        "wpimath": public(wpimath),
        "members": {name: public(getattr(wpimath, name)) for name in CLASSES},
    },
}, indent=1))
