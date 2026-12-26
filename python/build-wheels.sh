#!/bin/sh
# Build the robotpy-tempo wheels: the Rust core for each target, then one wheel
# per platform into python/dist-wheels/. One wheel set serves RobotPy 2026 and
# 2027; tempo reads the year from the installed RobotPy.
#
#   manylinux_<glibc>_x86_64   desktop Linux x86-64
#   win_amd64                  desktop Windows x86-64
#   manylinux_<glibc>_aarch64  SystemCore, and AArch64 Linux desktops
#   any                        the roboRIO library, under tempo/native/roborio/
#
# PyPI refuses linux_roborio wheels, and the 2026 installer downloads only
# those or platform-independent ones for a roboRIO; pip prefers a platform
# wheel, so every other computer with a wheel of its own takes that one. The
# <glibc> in a manylinux tag is the newest glibc symbol version the library
# imports. macOS wheels need a macOS host and are not built here.
#
# <version> is the release in pyproject.toml.
# Every wheel drop needs a version of its own: RobotPy
# projects pin robotpy-tempo exactly, and pip, the installer's cache and
# `robotpy deploy` keep an installed version that already matches. The script
# refuses the version recorded in python/dist-wheels/VERSION by the last build.
#
# Toolchains (overridable through the environment):
#   FRC_GCC_PATH          roboRIO GCC, default ~/wpilib/2026/roborio/bin/arm-frc2025-linux-gnueabi-gcc
#   SYSTEMCORE_GCC_PATH   AArch64 GCC, default the one in ~/wpilib/$SYSTEMCORE_BUNDLE
#   SYSTEMCORE_BUNDLE     WPILib 2027 install whose SystemCore GCC is used, default 2027, or
#                         2027_alpha7 where 2027 has none
#   MINGW_GCC_PATH        MinGW-w64 GCC, default x86_64-w64-mingw32-gcc
#   TEMPO_SKIP_WINDOWS=1  build without the Windows wheel when MinGW is absent
#
# usage: sh python/build-wheels.sh <version>
set -eu

ROOT=$(cd "$(dirname "$0")/.." && pwd)
RUST="$ROOT/rust"
OUT="$ROOT/python/dist-wheels"
TARGET_DIR="${CARGO_TARGET_DIR:-$RUST/target}"
SONAME="-Clink-arg=-Wl,-soname,libtempo_core.so"

die() { echo "build-wheels: $*" >&2; exit 1; }

[ $# -eq 1 ] || die "usage: sh python/build-wheels.sh <version>"
VERSION=$1
if [ -f "$OUT/VERSION" ] && [ "$(cat "$OUT/VERSION")" = "$VERSION" ]; then
    die "$VERSION was the last version built; a new drop needs a new release version"
fi

command -v readelf >/dev/null 2>&1 || die "readelf (binutils) not found"

# the robot wheels carry bytecode for each CPython a robot runs (ROBOT_PYTHON in
# hatch_build.py), compiled by that interpreter.
for robot_python in 3.14 3.15; do
    variable="TEMPO_ROBOT_PYTHON_$(echo "$robot_python" | tr -d .)"
    eval "named=\${$variable:-}"
    [ -n "$named" ] || command -v "python$robot_python" >/dev/null 2>&1 \
        || die "CPython $robot_python not found; install it or set $variable"
done

FRC_GCC="${FRC_GCC_PATH:-$HOME/wpilib/2026/roborio/bin/arm-frc2025-linux-gnueabi-gcc}"
[ -x "$FRC_GCC" ] || die "roboRIO GCC not found at $FRC_GCC (set FRC_GCC_PATH)"

# the default takes the newest install on the machine that has a compiler; a named one is
# never replaced by another.
SYSTEMCORE_BUNDLES="${SYSTEMCORE_BUNDLE:-2027 2027_alpha7}"
SYSTEMCORE_GCC="${SYSTEMCORE_GCC_PATH:-}"
for bundle in $SYSTEMCORE_BUNDLES; do
    [ -z "$SYSTEMCORE_GCC" ] || break
    # an alpha install keeps it in systemcore/bin, a beta one in toolchain/<version>/systemcore/bin
    for gcc in "$HOME/wpilib/$bundle"/toolchain/*/systemcore/bin/aarch64-*-linux-gnu-gcc \
               "$HOME/wpilib/$bundle"/systemcore/bin/aarch64-*-linux-gnu-gcc; do
        if [ -x "$gcc" ]; then SYSTEMCORE_GCC=$gcc; fi
    done
done
[ -n "$SYSTEMCORE_GCC" ] && [ -x "$SYSTEMCORE_GCC" ] \
    || die "SystemCore GCC not found in ~/wpilib: $SYSTEMCORE_BUNDLES (set SYSTEMCORE_BUNDLE or SYSTEMCORE_GCC_PATH)"

MINGW_GCC="${MINGW_GCC_PATH:-x86_64-w64-mingw32-gcc}"
if [ "${TEMPO_SKIP_WINDOWS:-0}" = 1 ]; then
    BUILD_WINDOWS=0
elif command -v "$MINGW_GCC" >/dev/null 2>&1; then
    BUILD_WINDOWS=1
else
    die "$MINGW_GCC not found; install MinGW-w64 or set TEMPO_SKIP_WINDOWS=1"
fi

# the wheel frontend: uv when present, else python -m build.
if command -v uv >/dev/null 2>&1; then
    wheel() { uv build --wheel --out-dir "$1" "$ROOT/python"; }
else
    python3 -c 'import build' 2>/dev/null || die "need uv or the python 'build' package"
    wheel() { python3 -m build --wheel --outdir "$1" "$ROOT/python" >/dev/null; }
fi

# newest GLIBC_x.y symbol version an ELF library imports, as "x y".
glibc_floor() {
    readelf -W --dyn-syms "$1" | grep -o 'GLIBC_[0-9][0-9.]*' | sed 's/GLIBC_//' \
        | sort -t. -k1,1n -k2,2n | tail -n 1 | tr . ' '
}

# the manylinux tag for a Linux library: its glibc floor and architecture. The
# library may link only the system libraries every manylinux platform has.
manylinux_tag() {
    for needed in $(readelf -d "$1" | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p'); do
        case "$needed" in
            libc.so.6|libm.so.6|libgcc_s.so.1|libpthread.so.0|libdl.so.2|librt.so.1) ;;
            ld-linux-*.so.*) ;;
            *) die "$1 links $needed, which a manylinux wheel cannot assume" ;;
        esac
    done
    set -- $(glibc_floor "$1") "$2"
    echo "manylinux_$1_$2_$3"
}

cd "$RUST"

echo "== Rust core: host"
cargo rustc --release -p tempo-core --lib -- "$SONAME"
echo "== Rust core: roboRIO ($FRC_GCC)"
CARGO_TARGET_ARM_UNKNOWN_LINUX_GNUEABI_LINKER="$FRC_GCC" \
    cargo rustc --release --target arm-unknown-linux-gnueabi -p tempo-core --lib -- "$SONAME"
echo "== Rust core: SystemCore ($SYSTEMCORE_GCC)"
CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER="$SYSTEMCORE_GCC" \
    cargo rustc --release --target aarch64-unknown-linux-gnu -p tempo-core --lib -- "$SONAME"
if [ "$BUILD_WINDOWS" -eq 1 ]; then
    echo "== Rust core: Windows ($MINGW_GCC)"
    CARGO_TARGET_X86_64_PC_WINDOWS_GNU_LINKER="$MINGW_GCC" \
        cargo rustc --release --target x86_64-pc-windows-gnu -p tempo-core --lib
else
    echo "build-wheels: TEMPO_SKIP_WINDOWS=1; no Windows wheels" >&2
fi

HOST_LIB="$TARGET_DIR/release/libtempo_core.so"
ROBORIO_LIB="$TARGET_DIR/arm-unknown-linux-gnueabi/release/libtempo_core.so"
SYSTEMCORE_LIB="$TARGET_DIR/aarch64-unknown-linux-gnu/release/libtempo_core.so"
WINDOWS_LIB="$TARGET_DIR/x86_64-pc-windows-gnu/release/tempo_core.dll"

LINUX_TAG=$(manylinux_tag "$HOST_LIB" "$(uname -m)")
SYSTEMCORE_TAG=$(manylinux_tag "$SYSTEMCORE_LIB" aarch64)

rm -rf "$OUT"
mkdir -p "$OUT"

build() {
    lib=$1 platform=$2
    echo "== wheel: $platform"
    TEMPO_NATIVE_LIB=$lib TEMPO_WHEEL_PLATFORM=$platform TEMPO_WHEEL_VERSION=$VERSION \
        wheel "$OUT"
}

build "$HOST_LIB" "$LINUX_TAG"
if [ "$BUILD_WINDOWS" -eq 1 ]; then build "$WINDOWS_LIB" win_amd64; fi
build "$SYSTEMCORE_LIB" "$SYSTEMCORE_TAG"
build "$ROBORIO_LIB" roborio

echo "$VERSION" > "$OUT/VERSION"

echo
echo "Wheels in python/dist-wheels:"
(cd "$OUT" && ls -l -- *.whl)
echo "macOS wheels are not built here; they need a macOS host."
