import { describe, expect, it } from "vitest";
import { definedSymbols, definitionSources, stripDefined } from "./existing";
import type { CodeRegion } from "./types";
import { generateAutoCode } from "./codegen";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import type { AutoProject, PathProject } from "../workspace/projectStore";
import type { CodeLang } from "./types";

const LANGUAGES = ["java", "python", "cpp"] as const;

function generatedFixture(language: CodeLang) {
  const path: PathProject = {
    id: "route", name: "Route", createdAt: 1, updatedAt: 1,
    waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 2, y: 1, heading: { fixedRad: 0 } }],
    fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  };
  const auto: AutoProject = {
    id: "routine", name: "Routine", createdAt: 1, updatedAt: 1, semanticRevision: 1,
    root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "first", composerId: path.id },
      { kind: "wait", id: "pause", seconds: 0.25 },
    ] },
  };
  const generated = generateAutoCode(auto, language, {
    composer: (id) => id === path.id ? path : undefined,
    setlist: () => undefined, namedCommands: buildNamedCommandLookup([]),
  });
  if (!generated.ok) throw new Error("The generated fixture must emit in every language");
  return generated.value;
}

const JAVA_FILE = `package frc.robot;
public class TempoPaths {
  Composer depotRun = Composer.startAt(new Pose2d(1.55, 6.7, 0))
      .to(3.45, 6.65, new Rotation2d(0));
  Setlist depotSweep = Setlist.named("Depot Sweep").drive(depotRun);
}`;

const COMPOSER = {
  java: (name: string) => `Composer ${name} = Composer.startAt(new Pose2d(0, 0, 0));`,
  python: (name: string) => `${name} = (Composer.start_at(Pose2d(0, 0, 0)))`,
  cpp: (name: string) => `auto ${name} = tempo::Composer::start_at(tempo::Pose2d{0, 0, 0});`,
} as const;

const scaffold = (text: string): CodeRegion => ({ kind: "scaffold", text });
const authored = (text: string): CodeRegion => ({ kind: "authored", text, lines: {} });

describe("what the autos file already defines", () => {
  it("finds Composer declarations per language and nothing else", () => {
    const java = definedSymbols(JAVA_FILE, "java");
    expect([...java.composers]).toEqual(["depotRun"]);
    const py = definedSymbols("depotRun = (Composer.start_at(Pose2d(1, 2, 0))\n    .to(3, 4))\nsweep = (Setlist.named(\"Sweep\"))", "python");
    expect([...py.composers]).toEqual(["depotRun"]);
    const cpp = definedSymbols("auto depotRun = tempo::Composer::start_at(tempo::Pose2d{1, 2, 0});", "cpp");
    expect([...cpp.composers]).toEqual(["depotRun"]);
  });

  it.each(LANGUAGES)("finds generated %s Composer declarations with the first call on a new line", (language) => {
    const generated = generatedFixture(language);
    expect([...definedSymbols(generated.source, language).composers]).toEqual(["route"]);
  });

  it("removes only the blocks the file already has, and never touches the authored region", () => {
    const regions = [
      scaffold(`import com.tempo.*;

// Composer: "Depot Run"

Composer depotRun = Composer.startAt(new Pose2d(1.55, 6.7, 0))
    .to(3.45, 6.65, new Rotation2d(0));

// Composer: "Collect Balls"

Composer collectBalls = Composer.startAt(new Pose2d(1.55, 6.7, 0))
    .to(4.2, 6.3);

// Setlist: "Depot Sweep"

`),
      authored(`Setlist depotSweep = Setlist.named("Depot Sweep")\n    .drive(depotRun)\n    .drive(collectBalls);`),
    ];
    const r = stripDefined(regions, "java", definedSymbols(JAVA_FILE, "java"));
    expect(r.skipped).toEqual(["Depot Run"]);
    expect(r.regions[0].text).not.toContain("depotRun =");
    expect(r.regions[0].text).toContain('// Composer: "Collect Balls"');
    expect(r.regions[0].text).toContain("collectBalls =");
    expect(r.regions[0].text).not.toMatch(/\n{3,}/);
    expect(r.regions[1]).toBe(regions[1]);
    expect(r.full).toBe(r.regions[0].text + r.regions[1].text);
  });

  it("removes every definition when asked to keep only the document's own code", () => {
    const regions = [scaffold(`# Composer: "Depot Run"

depotRun = (Composer.start_at(Pose2d(1.55, 6.7, 0))
    .to(3.45, 6.65, 0))

# Setlist: "Depot Sweep"

`), authored(`depotSweep = (Setlist.named("Depot Sweep")\n    .drive(depotRun))`)];
    const r = stripDefined(regions, "python", { composers: new Set() }, true);
    expect(r.skipped).toEqual(["Depot Run"]);
    expect(r.regions[0].text).not.toContain("depotRun =");
    expect(r.regions[0].text).toContain('# Setlist: "Depot Sweep"');
  });

  it("leaves the code alone when the file defines none of it", () => {
    const regions = [scaffold(`// Composer: "Depot Run"\n\nComposer depotRun = Composer.startAt(new Pose2d(0, 0, 0));\n\n`)];
    const r = stripDefined(regions, "java", definedSymbols("class Empty {}", "java"));
    expect(r.skipped).toEqual([]);
    expect(r.regions[0].text).toBe(regions[0].text);
  });

  it.each(LANGUAGES)("removes a generated %s Composer and keeps the Setlist that uses it", (language) => {
    const generated = generatedFixture(language);
    const names = definedSymbols(generated.source, language);
    for (const all of [false, true]) {
      const result = stripDefined(generated.regions, language, all ? { composers: new Set() } : names, all);
      expect(result.skipped).toEqual(["Route"]);
      expect(result.full).not.toContain('Composer: "Route"');
      expect(result.full).not.toMatch(/\broute\s*=/);
      expect(result.full).toContain('Setlist: "Routine"');
      expect(result.regions.find((region) => region.kind === "authored"))
        .toBe(generated.regions.find((region) => region.kind === "authored"));
      expect(result.full).toMatch(/\.drive\(route\)/);
    }
  });

  it.each(LANGUAGES)("does not omit a %s definition the file declares under another name", (language) => {
    const generated = generatedFixture(language);
    expect(stripDefined(generated.regions, language, { composers: new Set(["routeComposer"]) }).full).toBe(generated.source);
  });

  it.each(LANGUAGES)("ignores %s declarations in comments and string literals", (language) => {
    const fake = COMPOSER[language]("phantom");
    const real = COMPOSER[language]("actual");
    const source = language === "python"
      ? `# ${fake}\ntext = """\n${fake}\n"""\n${real}`
      : language === "java" ? `// ${fake}\n/* ${fake} */\nString text = """\n${fake}\n""";\n${real}`
      : `// ${fake}\n/* ${fake} */\nconst char* text = R"sample(\n${fake}\n)sample";\n${real}`;
    expect([...definedSymbols(source, language).composers]).toEqual(["actual"]);
  });

  it.each(LANGUAGES)("preserves fake %s definition markers in multi-line literals", (language) => {
    const generated = generatedFixture(language);
    const marker = `${language === "python" ? "#" : "//"} Composer: "Fake"`;
    const body = `${marker}\n\n\n${COMPOSER[language]("fake")}`;
    const literal = language === "python" ? `text = """\n${body}\n"""\n`
      : language === "java" ? `String text = """\n${body}\n""";\n` : `const char* text = R"sample(\n${body}\n)sample";\n`;
    const regions = [scaffold(literal), ...generated.regions];
    const result = stripDefined(regions, language, { composers: new Set() }, true);
    expect(result.regions[0].text).toBe(literal);
    expect(result.skipped).not.toContain("Fake");
    expect(result.skipped).toContain("Route");
  });

  it("preserves custom source around a removed Composer block", () => {
    const generated = scaffold('// Composer: "Known"\n\nComposer known = Composer.startAt(new Pose2d(0, 0, 0))\n    .to(1, 0);\ncustomWork();\n');
    const result = stripDefined([generated], "java", { composers: new Set() }, true);
    expect(result.skipped).toEqual(["Known"]);
    expect(result.full).toContain("customWork();");
    expect(result.full).not.toContain("known =");
    const customPreamble = scaffold(generated.text.replace("Composer known", "customWork();\nComposer known"));
    expect(stripDefined([customPreamble], "java", { composers: new Set() }, true).full).toBe(customPreamble.text);
  });

  it("ignores a C++ declaration continued inside a line comment", () => {
    const source = `// example \\\n ${COMPOSER.cpp("phantom")}\n${COMPOSER.cpp("actual")}`;
    expect([...definedSymbols(source, "cpp").composers]).toEqual(["actual"]);
  });

  it.each(["6'000", "0xAB'CD", "0b10'10", "1.2'5", "L'c'", "u8'c'"])("keeps C++ declarations after %s", (literal) => {
    const source = `constexpr auto value = ${literal};\n${COMPOSER.cpp("actual")}`;
    expect([...definedSymbols(source, "cpp").composers]).toEqual(["actual"]);
  });
});

describe("definitionSources", () => {
  it.each([
    ["java", 'Composer a = Composer.startAt(new Pose2d(1, 2, 0))\n    .to(3, 4);\nSetlist b = Setlist.named("B")\n    .drive(a);\nint c = 1;', ["Composer a = Composer.startAt(new Pose2d(1, 2, 0))\n    .to(3, 4);", 'Setlist b = Setlist.named("B")\n    .drive(a);']],
    ["python", 'a = (Composer\n    .to(3, 4))\n\nb = (Setlist.named("B")\n    .drive(a))\nc = 1', ["a = (Composer\n    .to(3, 4))", 'b = (Setlist.named("B")\n    .drive(a))']],
    ["cpp", 'auto a = tempo::Composer::start_at(p)\n    .to(3, 4);\nauto b = tempo::Setlist::named("B")\n    .drive(std::move(a));\nint c = 1;', ["auto a = tempo::Composer::start_at(p)\n    .to(3, 4);", 'auto b = tempo::Setlist::named("B")\n    .drive(std::move(a));']],
  ] as const)("reads whole %s statements, brackets included", (lang, source, statements) => {
    expect([...definitionSources(source, lang).values()].map((entry) => entry.text)).toEqual(statements);
  });
});
