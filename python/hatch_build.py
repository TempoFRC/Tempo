"""Build a robotpy-tempo wheel: one per platform, each serving every supported WPILib year."""

import ast
import importlib.util
import os
import re
from pathlib import Path
import runpy
import shutil
import subprocess
import sysconfig
import tempfile

from hatchling.builders.hooks.plugin.interface import BuildHookInterface
from hatchling.metadata.plugin.interface import MetadataHookInterface


# native library file names by loader platform; tempo/_native.py looks for the
# same names next to itself.
NATIVE_NAMES = {"libtempo_core.so", "libtempo_core.dylib", "tempo_core.dll"}

# the robots a wheel serves. PyPI refuses the linux_roborio and linux_systemcore
# tags. robotpy-installer 2027 also downloads manylinux_2_17 to manylinux_2_38
# aarch64 wheels for a SystemCore, so its wheel is a manylinux AArch64 one; the
# 2026 installer downloads only linux_roborio and platform-independent wheels
# for a roboRIO, so its library rides in the py3-none-any wheel, under
# tempo/native/roborio/ where tempo/_native.py loads it on a roboRIO only.
# Each robot's entry is the ELF e_machine its library must carry (0x28 ARM,
# 0xB7 AArch64) and the library's path in the wheel.
ROBOTS = {
    "roborio": (0x28, "tempo/native/roborio/libtempo_core.so"),
    "systemcore": (0xB7, "tempo/libtempo_core.so"),
}


# the CPythons each robot's RobotPy runs. RobotPy starts robot code with
# `python -O`, which reads `.opt-1.pyc` files, and robot code cannot write into
# the installed package, so without them every module compiles from source on
# every boot: about 5 s of a roboRIO's startup for Tempo's modules, and on the
# robot loop for a module first imported there (2026-10-28).
#
# RobotPy 2026 runs CPython 3.14 on the roboRIO (3.14.2 on the bench roboRIO,
# 2026-11-30). One SystemCore wheel serves every supported RobotPy 2027, and
# those run two interpreters: RobotPy 2027.0.0a8 publishes its SystemCore wheels
# as cp315, and robotpy-installer 2027.0.0a11 installs CPython 3.15 for a project
# on 2027.0.0a8 or later and 3.14 for an earlier one. Bytecode is named for the
# interpreter that reads it, so the wheel carries a set for each.
ROBOT_PYTHON = {
    "roborio": [(3, 14)],
    "systemcore": [(3, 14), (3, 15)],
}

# compiles each (source, bytecode) pair it is handed as optimization level 1
# with checked-hash invalidation: the interpreter checks the bytecode against
# the source's hash, not its modification time, which installing the wheel
# changes. A pre-release interpreter is refused: the bytecode format can change
# until a version's first release candidate, and a robot runs a final release.
_COMPILE = """
import json, py_compile, sys
want = tuple(json.loads(sys.argv[1]))
if sys.version_info[:2] != want:
    sys.exit("robot bytecode needs CPython %d.%d; this is %d.%d" % (want + sys.version_info[:2]))
if sys.version_info.releaselevel != "final":
    sys.exit("robot bytecode needs a final CPython %d.%d release; this is %s"
             % (want + (sys.version.split()[0],)))
for source, target, name in json.loads(sys.stdin.read()):
    py_compile.compile(source, cfile=target, dfile=name, doraise=True, optimize=1,
                       invalidation_mode=py_compile.PycInvalidationMode.CHECKED_HASH)
"""


def robot_bytecode(sources, out_dir, version):
    """compile `sources`, (path on disk, path in the wheel) pairs, to the
    `-O` bytecode of CPython `version` under `out_dir`, returning (bytecode
    on disk, path in the wheel) pairs. The interpreter is
    TEMPO_ROBOT_PYTHON_<major><minor> (TEMPO_ROBOT_PYTHON_315), else
    `python<major>.<minor>` on the PATH."""
    variable = "TEMPO_ROBOT_PYTHON_%d%d" % version
    interpreter = os.environ.get(variable) or shutil.which("python%d.%d" % version)
    if not interpreter:
        raise ValueError("robot wheels carry -O bytecode for CPython %d.%d; install it or set %s"
                         % (version + (variable,)))
    tag = "cpython-%d%d" % version
    jobs, out = [], []
    for source, name in sources:
        wheel_path = Path(name)
        pyc_name = f"{wheel_path.stem}.{tag}.opt-1.pyc"
        target = Path(out_dir) / wheel_path.parent / "__pycache__" / pyc_name
        jobs.append((str(source), str(target), str(wheel_path)))
        out.append((target, (wheel_path.parent / "__pycache__" / pyc_name).as_posix()))
    import json
    subprocess.run([interpreter, "-c", _COMPILE, json.dumps(version)],
                   input=json.dumps(jobs), text=True, check=True)
    return out


def elf_machine(path):
    """the ELF e_machine field, or None when the file is not ELF."""
    header = Path(path).read_bytes()[:20]
    if header[:4] != b"\x7fELF":
        return None
    order = "little" if header[5] == 1 else "big"
    return int.from_bytes(header[18:20], order)


def wheel_platform(library):
    """(platform tag, robot or None) of the wheel carrying `library`.

    TEMPO_WHEEL_PLATFORM names the tag outright, or `roborio` for the
    py3-none-any wheel that carries the roboRIO library. A manylinux AArch64 tag
    is the SystemCore wheel. A robot's library is checked against its
    architecture. Without the variable the wheel takes the building
    interpreter's platform.
    """
    platform = os.environ.get("TEMPO_WHEEL_PLATFORM") or sysconfig.get_platform()
    platform = platform.replace("-", "_").replace(".", "_")
    if platform in ("linux_roborio", "linux_systemcore"):
        raise ValueError(f"PyPI refuses {platform} wheels; name the roboRIO wheel `roborio` "
                         "and the SystemCore wheel manylinux_<glibc>_aarch64")
    robot = ("roborio" if platform == "roborio"
             else "systemcore" if re.fullmatch(r"manylinux_[0-9]+_[0-9]+_aarch64", platform)
             else None)
    if robot is not None:
        machine, _ = ROBOTS[robot]
        if library.name != "libtempo_core.so" or elf_machine(library) != machine:
            raise ValueError(f"{library} is not a {robot} build of libtempo_core.so")
    return ("any" if robot == "roborio" else platform), robot


def supported_years(package):
    """SUPPORTED_YEARS from tempo/_wpilib_version.py, read without importing tempo."""
    tree = ast.parse((Path(package) / "_wpilib_version.py").read_text(encoding="utf-8"))
    return next(ast.literal_eval(node.value) for node in tree.body
                if isinstance(node, ast.Assign) and any(
                    isinstance(target, ast.Name) and target.id == "SUPPORTED_YEARS"
                    for target in node.targets))


def wheel_version(release):
    """TEMPO_WHEEL_VERSION must match the release; legacy rc releases allow posts.

    A RobotPy project pins robotpy-tempo exactly, and pip, the installer's
    cache and `robotpy deploy` all keep an installed version once it matches,
    so wheels with changed contents need a version of their own.
    """
    version = os.environ.get("TEMPO_WHEEL_VERSION") or release
    legacy = re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+rc[0-9]+", release)
    pattern = re.escape(release) + (r"(\.post[0-9]+)?" if legacy else "")
    if not re.fullmatch(pattern, version):
        raise ValueError(f"TEMPO_WHEEL_VERSION={version} does not match release {release}")
    return version


class CustomMetadataHook(MetadataHookInterface):
    def update(self, metadata):
        metadata["version"] = wheel_version(self.config["version"])


class CustomBuildHook(BuildHookInterface):
    def initialize(self, version, build_data):
        root = Path(self.root).parent
        generator = root / "tools/packs/sync-bundled-pack.py"
        if generator.is_file() and (root / "assets/fields/manifest.tsv").is_file():
            spec = importlib.util.spec_from_file_location("bundled_packs", generator)
            registry = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(registry)
            registry.sync(root)
        # Source archives carry the synchronized registry. The wheel serves every
        # year, and tempo picks the year's default pack from the installed RobotPy.
        package = Path(self.root) / "tempo"
        defaults = runpy.run_path(str(package / "_pack_defaults.py"))["DEFAULTS"]
        missing = [year for year in supported_years(package) if year not in defaults]
        if missing:
            raise ValueError(f"No bundled pack default for WPILib {missing}")
        rows = (package / "packs/manifest.tsv").read_text(encoding="utf-8").splitlines()
        ids = {row.split("\t")[0] for row in rows if row and not row.startswith("#")}
        if any(pack not in ids for pack in defaults.values()) \
                or any(not (package / f"packs/{frame}{pack}.toml").is_file()
                       for pack in ids for frame in ("", "center/")):
            raise ValueError("Bundled pack resources do not match the registry")
        # generated files stay outside the project tree: hatchling adds a
        # force-included source under the root a second time when the output
        # directory sits inside it.
        self.work_dir = Path(tempfile.mkdtemp(prefix="tempo-wheel-"))
        build_data.setdefault("force_include", {})

        # a native library left in the source tree would be packaged as well:
        # into a pure wheel, or beside the library TEMPO_NATIVE_LIB names.
        stray = sorted(p.name for p in package.glob("*tempo_core*")
                       if p.suffix in {".so", ".dylib", ".dll"})
        if stray:
            raise ValueError(f"remove {', '.join(stray)} from {package} before building")

        # TEMPO_NATIVE_LIB names a prebuilt core to ship in the wheel, beside
        # tempo/_native.py or, for the roboRIO, under tempo/native/roborio/. The
        # wheel is tagged py3-none-<platform>; the library is loaded through
        # ctypes, so no Python ABI is involved.
        native = os.environ.get("TEMPO_NATIVE_LIB")
        if native and self.target_name == "wheel":
            library = Path(native)
            if not library.is_file() or library.name not in NATIVE_NAMES:
                raise ValueError(f"TEMPO_NATIVE_LIB={native} is not one of {sorted(NATIVE_NAMES)}")
            platform, robot = wheel_platform(library)
            inside = ROBOTS[robot][1] if robot else f"tempo/{library.name}"
            build_data["force_include"][str(library.resolve())] = inside
            build_data["pure_python"] = platform == "any"
            build_data["tag"] = f"py3-none-{platform}"
            if robot is not None:
                sources = [(path, path.relative_to(package.parent).as_posix())
                           for path in sorted(package.rglob("*.py"))
                           if "__pycache__" not in path.parts]
                for python in ROBOT_PYTHON[robot]:
                    for compiled, name in robot_bytecode(sources, self.work_dir / "bytecode",
                                                         python):
                        build_data["force_include"][str(compiled)] = name

    def finalize(self, version, build_data, artifact_path):
        shutil.rmtree(self.work_dir, ignore_errors=True)
