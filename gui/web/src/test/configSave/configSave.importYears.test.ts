import { describe, expect, it, vi } from "vitest";
vi.mock("../../features/robot/constantStore", async (original) => ({ ...(await original<typeof import("../../features/robot/constantStore")>()),
  readConnectedConstants: vi.fn(async () => null), sourceConstantValues: vi.fn(() => ({})) }));
import { setProjectGradleRio } from "../../code/wpilibNames";
import { importYears } from "../../code/wpilibYearNames";
import { fileYears, respellForYear } from "../../features/robot/code/yearSpelling";
import { changeWpilibYear } from "../../features/robotCode/writtenFiles";
import { checkReadBack, disk, installFlow, pathOf, robot, setHome, setupFile, useRobotStore, useSettingsStore, writeCodeFileNow, writeRobotProject, type Lang } from "./flowHarness";

type Year = "2026" | "2027";
const LANGUAGES: Lang[] = ["java", "python", "cpp"];
const OTHER = (year: Year): Year => year === "2026" ? "2027" : "2026";

/** real imports of one year alone that Tempo has no translation for. */
const ONE_YEAR: Record<Lang, Record<Year, string>> = {
  java: { 2026: "import edu.wpi.first.wpilibj.Notifier;", 2027: "import org.wpilib.system.Notifier;" },
  python: { 2026: "from wpimath import applyDeadband", 2027: "from wpimath import TwoDeadWheelOdometry" },
  cpp: { 2026: "#include <wpi/json.h>", 2027: "#include <wpi/util/json.hpp>" },
};
/** real imports with a known spelling in each year. */
const TRANSLATED: Record<Lang, Record<Year, string>> = {
  java: { 2026: "import edu.wpi.first.math.geometry.Pose2d;", 2027: "import org.wpilib.math.geometry.Pose2d;" },
  python: { 2026: "from wpimath.geometry import Pose2d", 2027: "from wpimath import Pose2d" },
  cpp: { 2026: "#include <frc/geometry/Pose2d.h>", 2027: "#include <wpi/math/geometry/Pose2d.hpp>" },
};
const ANCHOR: Record<Lang, RegExp> = { java: /^import com\.tempo\.config\.TempoConfig;$/m, python: /^from tempo import \($/m, cpp: /^#include <tempo\/TempoConfig\.h>$/m };
const massCall = (lang: Lang, value: number) => lang === "java" ? `.withMass(${value})` : `.with_mass(${value})`;
const MASS = /\.with_?[Mm]ass\([^)]*\)/;
const TEAM: Record<Lang, { path: string; text: string; marker: string }> = {
  java: { path: "frc/robot/Drive.java", text: "package frc.robot;\n\npublic class Drive {\n    private int x = 1;\n\n    private int z = 3;\n}\n", marker: "// tempo:begin config-imports\n" },
  python: { path: "drive.py", text: "OTHER = 1\n", marker: "# tempo:begin config-imports\n" },
  cpp: { path: "Drive.h", text: "#pragma once\n\nclass Drive {\n public:\n  int x = 1;\n};\n", marker: "// tempo:begin config-imports\n" },
};

/** a project written for `spelled`, holding `line`, in a whole setup file or a marked block, with the setting on `setting` and no change made. */
async function project(lang: Lang, shape: "file" | "block", spelled: Year, setting: Year, line: string): Promise<string> {
  useSettingsStore.getState().update({ defaultLang: lang, wpilibYear: spelled });
  let path = pathOf(lang);
  if (shape === "block") {
    path = TEAM[lang].path;
    disk.set(path, TEAM[lang].text);
    setHome("setup", { path, kind: "block" });
  }
  await writeRobotProject([setupFile()]);
  const text = disk.get(path)!;
  disk.set(path, shape === "block" ? text.replace(TEAM[lang].marker, `${TEAM[lang].marker}${line}\n`) : text.replace(ANCHOR[lang], (found) => `${line}\n${found}`));
  useSettingsStore.setState({ wpilibYear: setting });
  await checkReadBack(["config"]);
  return path;
}

describe("which year an import belongs to, from the libraries", () => {
  it.each([
    ["cpp", "#include <wpi/json.h>", ["2026"]], ["cpp", "#include <wpi/SmallVector.h>", ["2026"]], ["cpp", "#include <wpi/util/json.hpp>", ["2027"]],
    ["cpp", "#include <frc/Timer.h>", ["2026"]], ["cpp", "#include <units/length.h>", ["2026"]], ["cpp", "#include <wpi/units/length.hpp>", ["2027"]],
    ["cpp", "#include <Eigen/Core>", []], ["cpp", "#include <vector>", []], ["cpp", "#include <frc/NotAHeader.h>", []],
    ["python", "from wpimath import applyDeadband", ["2026"]], ["python", "from wpimath import angleModulus", ["2026"]], ["python", "from wpimath import units", []],
    ["python", "from wpimath import Translation2d", ["2027"]], ["python", "from wpimath.geometry import Translation2d", ["2026"]],
    ["python", "from wpimath.units import inchesToMeters as inches", ["2026"]], ["python", "from wpimath.units import inches_to_meters", ["2027"]],
    ["python", "import wpimath.geometry as geometry", ["2026"]], ["python", "from team_units import inches_to_meters", []],
    ["python", "from wpimath import (\n    Translation2d,  # applyDeadband\n)", ["2027"]],
    ["java", "import edu.wpi.first.wpilibj.Timer;", ["2026"]], ["java", "import org.wpilib.system.Timer;", ["2027"]], ["java", "import static edu.wpi.first.units.Units.Inches;", ["2026"]],
    ["java", "import edu.wpi.first.math.geometry.*;", ["2026"]], ["java", "import java.util.List;", []], ["java", "import edu.wpi.first.math.NotAClass;", []],
  ] as [Lang, string, Year[]][])("%s %s", (lang, line, years) => {
    expect(importYears(line, lang)).toEqual(years);
  });

  it("does not take a 2026 file's wpi headers for 2027 names", () => {
    expect(fileYears("#include <wpi/json.h>\n#include <frc/Timer.h>\n", "cpp")).toEqual(["2026"]);
    expect(fileYears("#include <wpi/SmallVector.h>\nwpi::math::MathSharedStore::Report();\n", "cpp")).toEqual(["2026"]);
    expect(fileYears("from wpimath import applyDeadband\n", "python")).toEqual(["2026"]);
  });

  it("reports only a name the year really lacks", () => {
    const report = (text: string, lang: Lang, year: Year) => { const found = new Set<string>(); respellForYear(text, lang, year, found); return [...found]; };
    expect(report("#include <wpi/json.h>\n", "cpp", "2026")).toEqual([]);
    expect(report("#include <wpi/json.h>\n", "cpp", "2027")).toEqual(["wpi/json.h"]);
    expect(report("from wpimath import applyDeadband\n", "python", "2026")).toEqual([]);
    expect(report("from wpimath import applyDeadband\n", "python", "2027")).toEqual(["from wpimath import applyDeadband"]);
  });

  it.each([
    ["2027.1-1.0-beta", "UnitConversions", "getNeo"], ["2027.0.0-alpha-8", "Units", "getNEO"], [null, "UnitConversions", "getNeo"],
  ])("spells Java's renamed converters and NEO for a project on %s", (release, converters, neo) => {
    const old = "import edu.wpi.first.math.util.Units;\nm = Units.lbsToKilograms(125) + units.Units.Meters.of(1); motor = DCMotor.getNEO(1); // Units.lbsToKilograms\n";
    const next = `import org.wpilib.math.util.${converters};\nm = ${converters}.lbsToKilograms(125) + units.Units.Meters.of(1); motor = DCMotor.${neo}(1); // Units.lbsToKilograms\n`;
    setProjectGradleRio(release);
    try {
      const unknown = new Set<string>();
      expect(respellForYear(old, "java", "2027", unknown)).toBe(next);
      expect(respellForYear(next, "java", "2027", unknown)).toBe(next);
      expect(respellForYear(next, "java", "2026", unknown)).toBe(old);
      expect([...unknown]).toEqual([]);
    } finally { setProjectGradleRio(null); }
  });

  it("leaves WPILib's own `Units` class alone", () => {
    const measure = "import org.wpilib.units.Units;\nm = Units.Meters.of(1);\n";
    expect(respellForYear(measure, "java", "2027")).toBe(measure);
  });

  it("translates only to a name the year has", () => {
    // 2027 renamed these: the old name has no class or export to move to.
    const swerve = "import edu.wpi.first.math.kinematics.SwerveModuleState;\n", chassis = "from wpimath.kinematics import ChassisSpeeds\n", tunable = "#include <wpi/units/tunable.hpp>\n";
    expect(respellForYear(swerve, "java", "2027")).toBe(swerve);
    expect(respellForYear(chassis, "python", "2027")).toBe(chassis);
    expect(respellForYear(tunable, "cpp", "2026")).toBe(tunable);
  });
});

describe.each(LANGUAGES)("%s", (lang) => {
  describe.each(["file", "block"] as const)("in a %s", (shape) => {
    installFlow();
    describe.each(["2026", "2027"] as const)("to %s", (target) => {
      const source = OTHER(target);

      it("an import the year has never blocks a save", async () => {
        const line = ONE_YEAR[lang][target];
        const path = await project(lang, shape, target, source, line);
        const before = disk.get(path)!;
        changeWpilibYear(target);
        useRobotStore.getState().setRobot({ mass: "70 kg" });
        await writeCodeFileNow(setupFile());
        expect(disk.get(path)).toBe(before.replace(MASS, massCall(lang, 70)));
        expect(disk.get(path)).toContain(line);
      });

      it("a real old-year import with a translation is translated", async () => {
        const path = await project(lang, shape, source, source, TRANSLATED[lang][source]);
        changeWpilibYear(target);
        useRobotStore.getState().setRobot({ mass: "70 kg" });
        await writeCodeFileNow(setupFile());
        expect(disk.get(path)).toContain(TRANSLATED[lang][target]);
        expect(disk.get(path)).not.toContain(TRANSLATED[lang][source]);
      });

      it("a real old-year import with no translation is refused by name", async () => {
        const line = ONE_YEAR[lang][source];
        const path = await project(lang, shape, source, source, line);
        const before = disk.get(path)!;
        changeWpilibYear(target);
        useRobotStore.getState().setRobot({ mass: "70 kg" });
        await expect(writeCodeFileNow(setupFile())).rejects.toThrow(`Change ${line} in the file by hand`);
        expect(disk.get(path)).toBe(before);
        expect(robot().mass).toBe("70 kg");
      });
    });
  });
});
