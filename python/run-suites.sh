#!/bin/sh
# run the Python suite on the default and RobotPy interpreters, then the
# whole-robot simulation suite (robot_sim/) on the RobotPy one; fail if any fails.
#
# WPILib adapter tests use importorskip("commands2"). The RobotPy run is required
# to exercise them; a bare pytest run can report success with the adapter skipped.
#
# usage: cd python && sh run-suites.sh [extra pytest args...]
set -eu

cd "$(dirname "$0")"

# the robotpy interpreter, in order of preference: an explicit override, the
# local venv, then the default interpreter when RobotPy is already there.
WPI_PYTHON="${TEMPO_WPI_PYTHON:-}"
if [ -z "$WPI_PYTHON" ] && [ -x .venv-wpi/bin/python ]; then
    WPI_PYTHON=.venv-wpi/bin/python
fi
if [ -z "$WPI_PYTHON" ] && python -c 'import commands2' 2>/dev/null; then
    WPI_PYTHON=python
fi

# validate commands2 even when the interpreter was explicitly selected.
# a nonempty override can still point to an environment without RobotPy.
if [ -n "$WPI_PYTHON" ] && ! "$WPI_PYTHON" -c 'import commands2' 2>/dev/null; then
    echo "TEMPO_WPI_PYTHON=$WPI_PYTHON has no commands2; not treating it as the"
    echo "robotpy interpreter." >&2
    WPI_PYTHON=
fi

status=0

echo "=== [1/3] default interpreter: python -m pytest ==="
python -m pytest "$@" || status=1

echo
if [ -z "$WPI_PYTHON" ]; then
    # a missing RobotPy environment leaves the adapter untested and fails the gate.
    echo "=== [2/3] robotpy interpreter: NOT FOUND; WPILib adapter UNGATED ==="
    echo "No interpreter with robotpy/commands2 was found, so tempo/wpi was not"
    echo "tested, nor the robot simulation. Create python/.venv-wpi with robotpy +"
    echo "robotpy-commands-v2, or"
    echo "point TEMPO_WPI_PYTHON at an interpreter that has them."
    exit 1
fi

# two interpreters sharing an environment import the same packages and collect
# the same tests, so stage 1 already gated tempo/wpi. Compared by sys.prefix,
# not by the path to the binary: a venv commonly symlinks the system one.
if [ "$("$WPI_PYTHON" -c 'import sys; print(sys.prefix)')" \
     = "$(python -c 'import sys; print(sys.prefix)')" ]; then
    echo "=== [2/3] robotpy interpreter: same as the default; already gated ==="
    if [ "$status" -eq 0 ]; then
        echo "The run above covered tempo/wpi."
    else
        echo "That run FAILED; see above."
    fi
else
    echo "=== [2/3] robotpy interpreter: $WPI_PYTHON -m pytest ==="
    "$WPI_PYTHON" -m pytest "$@" || status=1
fi

# real robot programs under RobotPy's HAL simulation, one interpreter per test.
# options pass through; a run given a test path, or any other bare argument
# such as an option value, leaves this stage out.
echo
paths=0
for arg in "$@"; do
    case "$arg" in
        -*) ;;
        *) paths=1 ;;
    esac
done
if [ "$paths" -eq 1 ]; then
    echo "=== [3/3] robot simulation: skipped for a run given bare arguments ==="
else
    echo "=== [3/3] robot simulation: $WPI_PYTHON -m pytest robot_sim ==="
    "$WPI_PYTHON" -m pytest robot_sim "$@" || status=1
fi

echo
if [ "$status" -eq 0 ]; then
    echo "All suites green."
else
    echo "At least one suite FAILED; see above."
fi
exit "$status"
