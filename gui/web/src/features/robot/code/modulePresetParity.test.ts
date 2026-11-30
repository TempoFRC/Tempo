import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import { repoRoot } from "../../../test/paths";
import type { Lang } from "../../../planner/types";
import { DEFAULT_ROBOT, type RobotConfig } from "../robotStore";
import { SWERVE_PRESETS, UNMEASURED_PRESET_COF, presetPatch } from "../swervePresets";
import { WHEEL_TREADS } from "../wheelTreads";
import { robotConfigCode } from "./robotCodegen";
import { robotSetupCode } from "./robotSetupCode";

// tests/fixtures/api/swerveModules.json is the table Java, Python and C++ check their
// SwerveModules factories against at run time. The editor's list is held to the same table
// here, and each binding's source is read for the gear members it declares, so a module,
// gear, ratio, wheel size or default tread cannot differ between the Robot screen and the
// library a generated config compiles against.
interface TableGear { java: string; cpp: string; ratio: number }
interface TableModule {
  vendor: string; factory: string; gearEnum: string; wheelRadiusM: number;
  defaultTread: string | null; defaultCof: number; gears: TableGear[];
}
const table = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/api/swerveModules.json"), "utf8")) as {
  treads: { java: string; cpp: string; cof: number }[];
  modules: TableModule[];
};

const SOURCES: Record<Lang, string> = {
  java: "java/src/main/java/com/tempo/config/SwerveModules.java",
  python: "python/tempo/swerve_modules.py",
  cpp: "cpp/include/tempo/SwerveModules.h",
};

function sourceFor(language: Lang): string {
  const source = readFileSync(resolve(repoRoot, SOURCES[language]), "utf8");
  return language === "python"
    ? source.replace(/"""[\s\S]*?"""|'''[\s\S]*?'''|#.*$/gm, "")
    : source.replace(/\/\*[\s\S]*?\*\/|\/\/.*$/gm, "");
}

function declarationBody(source: string, name: string, language: Lang): string {
  if (language === "python") {
    const match = new RegExp(`^    class ${name}\\b[^\\n]*\\n`, "m").exec(source);
    if (!match) return "";
    const tail = source.slice(match.index + match[0].length);
    const next = tail.search(/^    class\s/m);
    return next < 0 ? tail : tail.slice(0, next);
  }
  const match = new RegExp(`\\b(?:class|struct|enum(?:\\s+class)?)\\s+${name}\\b[^{}]*\\{`).exec(source);
  if (!match) return "";
  const start = match.index + match[0].length;
  let depth = 1;
  for (let index = start; index < source.length; index++) {
    if (source[index] === "{") depth++;
    if (source[index] === "}" && --depth === 0) return source.slice(start, index);
  }
  return "";
}

/**
 * The vendor, factory, gear enum and member a generated config names. Java calls
 * the factory by its short names and holds the enum in the static gear import.
 */
function generatedFactory(cfg: RobotConfig, language: Lang): [string, string, string, string] | null {
  const code = robotConfigCode(cfg, language);
  if (language === "java") {
    const call = /\.withModule\((\w+)\.(\w+)\(\s*(\w+)\s*,/.exec(code);
    if (!call) return null;
    const gear = new RegExp(`^import static com\\.tempo\\.config\\.SwerveModules\\.(\\w+)\\.${call[3]};$`, "m")
      .exec(robotSetupCode(cfg, "java", "2026").imports);
    const vendor = new RegExp(`^import com\\.tempo\\.config\\.SwerveModules\\.${call[1]};$`, "m")
      .test(robotSetupCode(cfg, "java", "2026").imports);
    return gear && vendor ? [call[1], call[2], gear[1], call[3]] : null;
  }
  const call = language === "cpp"
    ? /SwerveModules::(\w+)::(\w+)\(\s*tempo::SwerveModules::(\w+)::(\w+)\s*,/.exec(code)
    : /SwerveModules\.(\w+)\.(\w+)\(\s*SwerveModules\.(\w+)\.(\w+)\s*,/.exec(code);
  return call ? [call[1], call[2], call[3], call[4]] : null;
}

/** the members a gear enum declares, in order, with the ratio where the declaration carries it. */
function declaredGears(source: string, enumName: string, language: Lang): [string, number | null][] {
  const body = declarationBody(source, enumName, language);
  if (language === "java") {
    return [...body.slice(0, body.indexOf(";")).matchAll(/\b([A-Z][A-Z0-9_]*)\s*\(\s*([\d.]+)\s*\)/g)]
      .map((match) => [match[1], Number(match[2])]);
  }
  if (language === "python") {
    return [...body.matchAll(/^\s*([A-Z][A-Z0-9_]*)\s*=\s*([\d.]+)\s*$/gm)].map((match) => [match[1], Number(match[2])]);
  }
  return body.split(",").map((member) => member.trim()).filter(Boolean).map((member) => [member, null]);
}

describe("the editor's module presets against tests/fixtures/api/swerveModules.json", () => {
  it("lists exactly the table's modules, gears, ratios, wheel sizes and default treads", () => {
    const listed = SWERVE_PRESETS.map((preset) => ({
      factory: preset.factory,
      gearEnum: preset.gearEnum,
      wheelRadiusM: preset.wheelDiameterIn * 0.0254 / 2,
      defaultTread: WHEEL_TREADS.find((tread) => tread.id === preset.defaultTread)?.member ?? null,
      defaultCof: WHEEL_TREADS.find((tread) => tread.id === preset.defaultTread)?.cof ?? UNMEASURED_PRESET_COF,
      gears: preset.ratios.map((ratio) => ({ java: ratio.member, cpp: ratio.cppMember ?? ratio.member, ratio: ratio.reduction })),
    })).sort((a, b) => a.factory.localeCompare(b.factory));
    const expected = table.modules.map(({ vendor, factory, ...module }) => ({ factory: `${vendor}.${factory}`, ...module }))
      .sort((a, b) => a.factory.localeCompare(b.factory));
    expect(listed.map(({ wheelRadiusM: _radius, ...module }) => module)).toEqual(expected.map(({ wheelRadiusM: _radius, ...module }) => module));
    listed.forEach((module, index) => expect(module.wheelRadiusM, module.factory).toBeCloseTo(expected[index].wheelRadiusM, 12));
  });

  it("names each module and each of its gears once", () => {
    expect(new Set(SWERVE_PRESETS.map((preset) => preset.label)).size).toBe(SWERVE_PRESETS.length);
    for (const preset of SWERVE_PRESETS) {
      expect(new Set(preset.ratios.map((ratio) => ratio.name)).size, preset.label).toBe(preset.ratios.length);
    }
  });

  it("offers exactly the table's wheel treads", () => {
    expect(WHEEL_TREADS.map(({ member, cppMember, cof }) => ({ java: member, cpp: cppMember, cof }))).toEqual(table.treads);
  });
});

describe.each(["java", "python", "cpp"] as const)("%s module factory source parity", (language) => {
  it("declares the table's gear enums with the same members in the same order", () => {
    const source = sourceFor(language);
    for (const module of table.modules) {
      const declared = declaredGears(source, module.gearEnum, language);
      expect(declared.map(([member]) => member), `${language} ${module.gearEnum}`)
        .toEqual(module.gears.map((gear) => language === "cpp" ? gear.cpp : gear.java));
      if (language !== "cpp") expect(declared.map(([, ratio]) => ratio), `${language} ${module.gearEnum}`).toEqual(module.gears.map((gear) => gear.ratio));
    }
  });

  it("declares every generated vendor factory, ratio enum and member", () => {
    const source = sourceFor(language);
    for (const preset of SWERVE_PRESETS) {
      for (const ratio of preset.ratios) {
        const cfg = {
          ...structuredClone(DEFAULT_ROBOT),
          swervePreset: { label: preset.label, ratio: ratio.name },
          modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, ...presetPatch(preset, ratio) })),
        };
        const call = generatedFactory(cfg, language);
        const label = `${preset.label} ${ratio.name}`;
        expect(call, `${label}: factory call`).not.toBeNull();
        const [vendor, factory, enumName, member] = call!;
        expect(`${vendor}.${factory}`, label).toBe(preset.factory);
        expect(enumName, label).toBe(preset.gearEnum);
        expect(member, label).toBe(language === "cpp" ? ratio.cppMember ?? ratio.member : ratio.member);
        const vendorBody = declarationBody(source, vendor, language);
        const factoryDeclaration = language === "python"
          ? new RegExp(`\\bdef\\s+${factory}\\s*\\(\\s*gear\\s*:\\s*"SwerveModules\\.${enumName}"[^)]*\\)\\s*->\\s*ModuleConfigs`)
          : new RegExp(`\\bModuleConfigs\\s+${factory}\\s*\\(\\s*${enumName}\\s+`);
        expect(vendorBody, `${label}: ${vendor}.${factory} declaration`).toMatch(factoryDeclaration);
        expect(declaredGears(source, enumName, language).map(([name]) => name), `${label}: ${enumName}.${member} declaration`).toContain(member);
      }
    }
  });

  it("does not mistake missing declarations for available APIs", () => {
    expect(declarationBody(sourceFor(language), "MissingFactory", language)).toBe("");
  });
});
