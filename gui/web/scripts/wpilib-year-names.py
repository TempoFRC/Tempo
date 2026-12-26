#!/usr/bin/env python3
"""The WPILib names that exist in only one of the two supported years.

Read from the libraries themselves: the Java classes and C++ headers in each
year's Maven artifacts, and the public names of each RobotPy module. A name in
both years is left out. Writes src/code/wpilibYearNames.generated.ts.

  python3 scripts/wpilib-year-names.py \\
    --maven-2026 ~/wpilib/2026/maven \\
    --maven-2027 ~/wpilib/2027_alpha8/maven --maven-2027 ~/wpilib/2027/maven \\
    --python-2026 <2026 venv>/bin/python \\
    --python-2027 <alpha-8 venv>/bin/python --python-2027 <beta venv>/bin/python

A repeated 2027 option takes the union, so a name any supported 2027 release has
is a 2027 name.
"""
import argparse
import glob
import json
import os
import re
import subprocess
import sys
import zipfile

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "code", "wpilibYearNames.generated.ts")
HEADER = (".h", ".hpp", ".inc", ".inl")
SKIPPED_GROUPS = ("/thirdparty/", "/ni-libraries/")
PYTHON_ROOTS = ["wpimath", "wpilib", "wpiutil", "wpinet", "ntcore", "hal", "commands2", "wpilib_drivers"]

# Run by each year's interpreter: every public name of every importable WPILib module.
PYTHON_PROBE = """
import importlib, importlib.metadata, json, pkgutil, sys
names = {}
for root in %r:
    try: top = importlib.import_module(root)
    except Exception: continue
    modules = [top]
    for info in pkgutil.walk_packages(getattr(top, "__path__", []), root + ".", onerror=lambda name: None):
        leaf = info.name.rsplit(".", 1)[-1]
        if leaf.startswith("_") or "test" in leaf or leaf == "main": continue
        try: modules.append(importlib.import_module(info.name))
        except BaseException: pass
    for module in modules:
        names[module.__name__] = sorted(name for name in dir(module) if not name.startswith("_"))
json.dump({"version": importlib.metadata.version("robotpy"), "names": names}, sys.stdout)
""" % (PYTHON_ROOTS,)


def artifacts(root, suffix):
    found = glob.glob(os.path.join(root, "**", f"*{suffix}"), recursive=True)
    return sorted(path for path in found if not any(group in path[len(root):] for group in SKIPPED_GROUPS))


def maven_names(roots):
    headers, classes, versions = set(), set(), set()
    for root in roots:
        root = os.path.expanduser(root)
        for path in artifacts(root, "-headers.zip"):
            with zipfile.ZipFile(path) as archive:
                headers |= {name for name in archive.namelist() if name.endswith(HEADER)}
        for path in artifacts(root, ".jar"):
            base = os.path.basename(path)
            match = re.fullmatch(r"[\w.]+-java-(\d[\w.-]*)\.jar", base)
            if not match or match.group(1).endswith(("sources", "javadoc")):
                continue
            if base.startswith("wpimath-java-"):
                versions.add(match.group(1))
            with zipfile.ZipFile(path) as archive:
                classes |= {name[:-6].replace("/", ".") for name in archive.namelist()
                            if name.endswith(".class") and "$" not in name and name.startswith(("edu/wpi/first/", "org/wpilib/"))}
    return headers, classes, sorted(versions)


def python_names(interpreter):
    out = subprocess.run([interpreter, "-I", "-B", "-c", PYTHON_PROBE], check=True, capture_output=True, text=True).stdout
    return json.loads(out)


def python_union(interpreters):
    """the names any of `interpreters` has, and their RobotPy versions."""
    names, versions = {}, []
    for interpreter in interpreters:
        read = python_names(interpreter)
        versions.append(read["version"])
        for module, public in read["names"].items():
            names[module] = sorted(set(names.get(module, [])) | set(public))
    return names, versions


def grouped(names, split):
    groups = {}
    for name in names:
        group, leaf = split(name)
        groups.setdefault(group, []).append(leaf)
    return {group: " ".join(sorted(groups[group])) for group in sorted(groups)}


def split_at(separator):
    def split(name):
        head, _, leaf = name.rpartition(separator)
        return head, leaf
    return split


def python_only(mine, other):
    only = {}
    for module in sorted(mine):
        if module not in other:
            only[module] = "*"
        else:
            names = sorted(set(mine[module]) - set(other[module]))
            if names:
                only[module] = " ".join(names)
    return only


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--maven-2026", action="append", required=True)
    parser.add_argument("--maven-2027", action="append", required=True)
    parser.add_argument("--python-2026", required=True)
    parser.add_argument("--python-2027", action="append", required=True)
    args = parser.parse_args()
    headers_26, classes_26, java_26 = maven_names(args.maven_2026)
    headers_27, classes_27, java_27 = maven_names(args.maven_2027)
    python_26 = python_names(args.python_2026)
    python_27, robotpy_27 = python_union(args.python_2027)
    table = {
        "java": {"2026": grouped(classes_26 - classes_27, split_at(".")), "2027": grouped(classes_27 - classes_26, split_at("."))},
        "cpp": {"2026": grouped(headers_26 - headers_27, split_at("/")), "2027": grouped(headers_27 - headers_26, split_at("/"))},
        "python": {"2026": python_only(python_26["names"], python_27), "2027": python_only(python_27, python_26["names"])},
    }
    sources = f"WPILib {', '.join(java_26)} and {', '.join(java_27)}, RobotPy {python_26['version']} and {', '.join(robotpy_27)}"
    text = (f"// generated by scripts/wpilib-year-names.py from {sources}; do not edit.\n"
            "// The names that exist in only one year, each group's names separated by spaces; \"*\" is a Python module of that year alone.\n"
            "export const WPILIB_YEAR_NAMES = " + json.dumps(table, indent=1, sort_keys=True) + " as const;\n")
    with open(OUT, "w", encoding="utf-8") as out:
        out.write(text)
    print(f"{sources}: {len(text)} bytes", file=sys.stderr)


if __name__ == "__main__":
    main()
