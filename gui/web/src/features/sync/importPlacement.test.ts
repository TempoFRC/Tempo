import { describe, expect, it } from "vitest";
import { defaultImportLine, validateImportPlacement } from "./importPlacement";

describe("Python import placement", () => {
  it.each([
    ["", 0],
    ["import math\n", 0],
    ["#!/usr/bin/env python3\nimport math\n", 1],
    ["# coding: utf-8\nimport math\n", 1],
    ["#!/usr/bin/env python3\n# -*- coding: utf-8 -*-\nimport math\n", 2],
    ["# copyright\n# coding=utf-8\nimport math\n", 2],
    ['"Module docs."\nimport math\n', 1],
    ['# copyright\n\n"""Module docs.\nMore docs.\n"""\nimport math\n', 5],
    ["r'''Module docs.\nRaw text.\n'''\nimport math\n", 3],
    ['u"Module docs."\nimport math\n', 1],
    ['(\n    # module docs\n    "First "\n    "second"\n)\nimport math\n', 5],
    ['"""Module docs."""', 1],
    ['"""Module docs."""\nfrom __future__ import annotations\nimport math\n', 2],
    ["from __future__ import annotations\nfrom __future__ import generator_stop\nimport math\n", 2],
    ["from __future__ import (\n    annotations,\n    generator_stop,\n)\nimport math\n", 4],
    ["from __future__ import (\n    # imported features\n    annotations,\n)\nimport math\n", 4],
    ["from __future__ import annotations, \\\n    generator_stop\nimport math\n", 2],
    ["from \\\n__future__ \\\nimport annotations\nimport math\n", 3],
    ["from __future__ import annotations", 1],
    ["\uFEFF#!/usr/bin/env python3\n# coding: utf-8\n'Robot code'\nfrom __future__ import annotations\nimport math\n", 4],
  ])("finds the protected header end in %j", (source, line) => {
    expect(defaultImportLine(source, "python")).toBe(line);
    expect(() => validateImportPlacement(source, "python", line)).not.toThrow();
    for (let earlier = 0; earlier < line; earlier++) {
      expect(() => validateImportPlacement(source, "python", earlier)).toThrow(/after the Python header/);
    }
  });

  it("does not treat a future import in a comment or string as executable", () => {
    const source = '# from __future__ import annotations\nvalue = """\nfrom __future__ import annotations\n"""\n';
    expect(defaultImportLine(source, "python")).toBe(0);
  });

  it("does not treat assigned or byte strings as the module docstring", () => {
    expect(defaultImportLine('value = "text"\n', "python")).toBe(0);
    expect(defaultImportLine('b"bytes"\n', "python")).toBe(0);
  });

  it("ignores syntax inside docstrings while preserving the complete literal", () => {
    const source = '"""Documentation with ( and #\nfrom __future__ import fake\nquote: \\"\n"""\nimport math\n';
    expect(defaultImportLine(source, "python")).toBe(4);
  });

  it.each(["\n", "\r\n", "\r"])("handles %j line endings consistently", (newline) => {
    const source = ['#!/usr/bin/env python3', '# coding: utf-8', '"""Robot', 'module"""', 'from __future__ import (', '    annotations,', ')', 'import math', ''].join(newline);
    expect(defaultImportLine(source, "python")).toBe(7);
    expect(() => validateImportPlacement(source, "python", 6)).toThrow();
    expect(() => validateImportPlacement(source, "python", 7)).not.toThrow();
  });

  it.each([
    '"""unfinished',
    '"unfinished\nimport math\n',
    '("unfinished parentheses"\n',
    'from __future__ import (\n    annotations,\n',
    'from __future__ import annotations, \\',
  ])("refuses an incomplete header in %j", (source) => {
    expect(() => defaultImportLine(source, "python")).toThrow(/Complete the Python header/);
  });

  it("does not require unrelated copyright comments to remain before imports", () => {
    expect(defaultImportLine("# copyright\n\nimport math\n", "python")).toBe(0);
  });
});

describe("Java import placement", () => {
  it.each([
    ["", 0],
    ["class Autos {}\n", 0],
    ["package frc.robot;\n\nclass Autos {}\n", 1],
    ["/* license */\npackage frc.robot;\nclass Autos {}\n", 2],
    ["package\n    frc.robot;\nclass Autos {}\n", 2],
    ["@Deprecated\npackage frc.robot;\n", 2],
    ["package frc.robot;", 1],
    ["\uFEFFpackage frc.robot;\r\nclass Autos {}\r\n", 1],
  ])("places imports after any package declaration in %j", (source, line) => {
    expect(defaultImportLine(source, "java")).toBe(line);
    expect(() => validateImportPlacement(source, "java", line)).not.toThrow();
    if (line) expect(() => validateImportPlacement(source, "java", line - 1)).toThrow(/after the Java package/);
  });

  it("ignores packages in comments and strings", () => {
    const source = '// package fake;\nclass Autos {\n  String text = "package fake;";\n}\n';
    expect(defaultImportLine(source, "java")).toBe(0);
  });

  it("rejects an unfinished package declaration", () => {
    expect(() => defaultImportLine("package frc.robot", "java")).toThrow(/Complete the Java package/);
  });
});

describe("import line validation", () => {
  it("defaults C++ to the first line", () => {
    expect(defaultImportLine("#pragma once\n#include <memory>\n", "cpp")).toBe(0);
  });

  it.each([-1, 0.5, Number.NaN, Number.POSITIVE_INFINITY, 3])("rejects invalid line %s", (line) => {
    expect(() => validateImportPlacement("line one\nline two\n", "cpp", line)).toThrow(/valid line/);
  });

  it("allows the end of the file with and without a trailing newline", () => {
    for (const source of ["first\nsecond", "first\nsecond\n"]) {
      expect(() => validateImportPlacement(source, "cpp", 2)).not.toThrow();
    }
  });
});
