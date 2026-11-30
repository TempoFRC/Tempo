import { describe, expect, it } from "vitest";
import { workspaceIsRedAlliance } from "./workspace";

describe("the alliance check a workspace file carries", () => {
  it("keeps a method name and its imports", () => {
    for (const code of ["AllianceFlipUtil::shouldFlip", "AllianceFlipUtil.should_flip", "frc.robot.Flip::red"]) {
      expect(workspaceIsRedAlliance(code, ["import frc.robot.util.AllianceFlipUtil;"]))
        .toEqual({ isRedAlliance: code, isRedAllianceImports: ["import frc.robot.util.AllianceFlipUtil;"] });
    }
    expect(workspaceIsRedAlliance("Flip::Red", ['#include "util/Flip.h"']).isRedAllianceImports).toEqual(['#include "util/Flip.h"']);
    expect(workspaceIsRedAlliance("Flip.red", ["from util.flip import Flip"]).isRedAllianceImports).toEqual(["from util.flip import Flip"]);
  });

  it("withholds anything that would run other code", () => {
    for (const code of ["() -> { Runtime.getRuntime().exec(\"x\"); return true; }", "lambda: __import__('os').system('x')", "Flip.red); evil("]) {
      expect(workspaceIsRedAlliance(code, ["import a.B;"])).toEqual({ isRedAllianceWithheld: true });
    }
    for (const code of [undefined, 7, null]) expect(workspaceIsRedAlliance(code, [])).toEqual({});
    expect(workspaceIsRedAlliance(undefined, [], true)).toEqual({ isRedAllianceWithheld: true });
    expect(workspaceIsRedAlliance("Flip.red", ["import os; os.system('x')", "#include \"a\"\nint x;", 3])).toEqual({ isRedAllianceWithheld: true });
  });

  it("keeps a Python parenthesized import", () => {
    for (const line of ["from util.flip import (\n    AllianceFlipUtil,\n)", "from util.flip import (AllianceFlipUtil)",
      "from util.flip import (\r\n    AllianceFlipUtil as Flip,\r\n    Other\r\n)", "from .flip import (\n    A,\n    B,\n)"]) {
      expect(workspaceIsRedAlliance("AllianceFlipUtil.should_flip", [line]))
        .toEqual({ isRedAlliance: "AllianceFlipUtil.should_flip", isRedAllianceImports: [line] });
    }
  });

  it("withholds the code when an import it needs can't be carried", () => {
    for (const line of ["from util.flip import (\n    A,\n)\nimport os", "from a import (b); evil()", "from a import (\n    b,  # note\n)",
      "from a import (\n    b c,\n)", "from a import ()", "from a import (,)", "import a.B ;", 'include "x"', 3]) {
      expect(workspaceIsRedAlliance("Flip.red", [line])).toEqual({ isRedAllianceWithheld: true });
    }
    expect(workspaceIsRedAlliance("Flip.red", "import a.B;")).toEqual({ isRedAllianceWithheld: true });
    expect(workspaceIsRedAlliance("Flip.red", Array.from({ length: 65 }, (_, index) => `import a.B${index};`))).toEqual({ isRedAllianceWithheld: true });
    expect(workspaceIsRedAlliance("Flip.red", [`import ${"a".repeat(300)};`])).toEqual({ isRedAllianceWithheld: true });
  });

  it("keeps a method name with no imports", () => {
    for (const imports of [undefined, null, []]) expect(workspaceIsRedAlliance("Flip.red", imports)).toEqual({ isRedAlliance: "Flip.red" });
  });
});
