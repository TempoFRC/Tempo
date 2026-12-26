import { formatQuantityText, SI_UNITS } from "../units/measurements";
import { useSettingsStore } from "../features/settings/settingsStore";
// what the person typing sees when a name is wrong, a bracket is missing, or a
// call is one the editor cannot model: the right line, in plain English.
import { describe, expect, it } from "vitest";
import { authoredRegion, emitDocumentCode } from "./emit";
import { composerDefinitionBlock, genComposerExpr, generatePathCode } from "./codegen";
import { parseAutoCode } from "./lowerSetlist";
import { parsePathCode } from "./lowerComposer";
import { parseChain } from "./chain";
import type { CodeLang } from "./types";
import {
  AUTOS, AUTO_LOOKUP, COLLECT_BALLS, COMMANDS, DEPOT_RUN, DEPOT_SWEEP, EFFECTS, EVERYTHING_AUTO, PATHS,
} from "./testFixtures";

function autoText(lang: CodeLang): string {
  const result = emitDocumentCode("auto", EVERYTHING_AUTO, lang, { auto: AUTO_LOOKUP });
  if (!result.ok) throw new Error("auto did not emit");
  return authoredRegion(result.regions).text;
}

function pathText(lang: CodeLang, path = DEPOT_RUN): string {
  const result = emitDocumentCode("path", path, lang, { effects: EFFECTS });
  if (!result.ok) throw new Error("path did not emit");
  return authoredRegion(result.regions).text;
}

/** 0-based index of the first line containing `needle`. */
function lineOf(text: string, needle: string): number {
  const index = text.split("\n").findIndex((line) => line.includes(needle));
  if (index < 0) throw new Error(`no line contains ${needle}`);
  return index;
}

const autoCtx = { current: EVERYTHING_AUTO, paths: PATHS, autos: AUTOS, commands: COMMANDS };

it.each(["java", "python", "cpp"] as const)("renders off-field %s document values for editing while every export entry point rejects them", (lang) => {
  const broken = structuredClone(DEPOT_RUN);
  broken.waypoints[1].x = 85;
  const result = emitDocumentCode("path", broken, lang, { effects: EFFECTS });
  expect(result.ok).toBe(false);
  if (result.ok) throw new Error("Invalid path exported");
  expect(result.issues[0].path).toBe("waypoints.1");
  expect(formatQuantityText(result.issues[0].message, SI_UNITS)).toContain("off the field (x = 85 m)");
  expect(result.authored?.text).toContain(".to(85,");
  const range = result.authored!.lines!["1"];
  expect(result.authored!.text.split("\n").slice(range.from, range.to + 1).join("\n")).toContain(".to(85,");
  expect(() => generatePathCode(broken, lang, EFFECTS)).toThrow("off the field");
  expect(() => genComposerExpr(broken, lang, EFFECTS)).toThrow("off the field");
  expect(() => composerDefinitionBlock(broken, "route", lang, EFFECTS)).toThrow("off the field");
});

it.each(["java", "python", "cpp"] as const)("unrepresentable crossing depth reports a blocking issue for paths and autos in %s", (lang) => {
  const broken = structuredClone(COLLECT_BALLS);
  broken.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: Number.MIN_VALUE }];
  const auto = { ...AUTO_LOOKUP, composer: (id: string) => id === DEPOT_RUN.id ? { ...broken, id } : AUTO_LOOKUP.composer(id) };
  for (const emit of [
    () => emitDocumentCode("path", broken, lang, { effects: EFFECTS }),
    () => emitDocumentCode("auto", DEPOT_SWEEP, lang, { auto }),
  ]) {
    const result = emit();
    expect(result.ok).toBe(false);
    if (!result.ok) expect(result.issues).toEqual(expect.arrayContaining([
      expect.objectContaining({ severity: "blocking", message: expect.stringMatching(/cannot be represented as a crossing depth/i) }),
    ]));
  }
  expect(broken.waypoints[1].crossings?.[0].allowanceM).toBe(Number.MIN_VALUE);
});

describe("unknown names", () => {
  it("lists every kind of definition when a Setlist step names nothing", () => {
    const text = autoText("java").replace(".drive(collectBalls)", ".drive(collectBallz)");
    const parsed = parseAutoCode(text, "java", autoCtx);
    expect(parsed).toMatchObject({ ok: false, line: lineOf(text, ".drive(collectBallz)") });
    if (parsed.ok) return;
    expect(parsed.message).toMatch(/^No path, auto, or command is named collectBallz\. /);
    expect(parsed.message).toContain("Paths in this project: collectBalls, backOut, depotRun, featuredRoute.");
    expect(parsed.message).toContain("Autos: backOutAuto, depotSweep.");
    expect(parsed.message).toContain("Commands: intakeCommand, shootCommand, aimCommand, deployCommand.");
  });

  it("reads a step's C++ command factory Library lacks as code only", () => {
    const text = autoText("cpp").replace("makeIntakeCommand();\neverythingAuto", "makeIntakeCommandd();\neverythingAuto");
    const parsed = parseAutoCode(text, "cpp", autoCtx);
    if (!parsed.ok) throw new Error(String(parsed.message));
    expect(JSON.stringify(parsed.doc.root)).toContain('"code":{"lang":"cpp","text":"makeIntakeCommandd"}');
  });

  it("names a C++ name a step passes that is no factory call", () => {
    const text = "auto twoNote = tempo::Setlist::named(\"Two Note\");\ntwoNote.then(spinUp);";
    const parsed = parseAutoCode(text, "cpp", autoCtx);
    expect(parsed).toMatchObject({ ok: false, line: 1 });
    if (!parsed.ok) expect(String(parsed.message)).toMatch(/^No path, auto, or command is named spinUp\./);
  });

  it("refuses a C++ local among a Setlist's steps that no step uses", () => {
    const text = autoText("cpp").replace("everythingAuto.drive(collectBalls);", "auto teamTelemetry = std::puts(\"Auto starting\");\neverythingAuto.drive(collectBalls);");
    expect(parseAutoCode(text, "cpp", autoCtx)).toEqual({
      ok: false, line: lineOf(text, "teamTelemetry"),
      message: "No step uses the local `teamTelemetry`. Keep code that is not a step's command outside the Setlist.",
    });
    // a command local stays a step's while a step moves it, and is refused once none does.
    const unused = autoText("cpp").replace("everythingAuto.then(std::move(intakeCommand_2));\n", "");
    expect(parseAutoCode(unused, "cpp", autoCtx)).toMatchObject({ ok: false, line: lineOf(unused, "auto intakeCommand_2"),
      message: expect.stringContaining("No step uses the local `intakeCommand_2`.") });
  });
});

describe("syntax", () => {
  it("names the line whose `)` is missing", () => {
    const text = autoText("java").replace(/(\.parallel\(\s*shootCommand,\s*\w+)\)/, "$1");
    const parsed = parseAutoCode(text, "java", autoCtx);
    const line = lineOf(text, ".parallel(");
    expect(parsed).toMatchObject({ ok: false, line });
    if (parsed.ok) return;
    expect(parsed.message).toMatch(new RegExp(`^Expected \`\\)\` to close \`\\.parallel\\(\` on line ${line + 1}`));
  });

  it("names the `.limits(` line when its `)` is missing in a path", () => {
    const text = pathText("java", { ...DEPOT_RUN, maxV: 3.2 }).replace(".limits(3.2, 3, 8.1)", ".limits(3.2, 3, 8.1");
    const parsed = parsePathCode(text, "java", { current: DEPOT_RUN, effects: EFFECTS });
    const line = lineOf(text, ".limits(");
    expect(parsed).toMatchObject({ ok: false, line });
    if (parsed.ok) return;
    expect(parsed.message).toMatch(new RegExp(`^Expected \`\\)\` to close \`\\.limits\\(\` on line ${line + 1}`));
  });

  it("asks for the `;` Java needs", () => {
    const text = pathText("java").replace(/;\s*$/, "");
    const parsed = parsePathCode(text, "java", { current: DEPOT_RUN, effects: EFFECTS });
    expect(parsed).toMatchObject({ ok: false, line: text.split("\n").length - 1 });
    if (parsed.ok) return;
    expect(parsed.message).toMatch(/^Expected `;`/);
  });

  it("refuses a number with a suffix", () => {
    const parsed = parseChain(".to(2.5f, 1)", "java");
    expect(parsed).toMatchObject({ ok: false, line: 0 });
    if (parsed.ok) return;
    expect(parsed.message).toContain("2.5f");
  });

  it("parses every lambda shape into the same chain", () => {
    for (const [lang, text] of [
      ["java", "c.step(Step.A, step -> step\n        .to(new Translation2d(1, 2))\n);"],
      ["python", 'c.step("A", lambda step: step\n        .to(Point2d(1, 2))\n)'],
      ["cpp", 'c.step("A", [](auto& step) { step\n        .to(tempo::Point2d{1, 2});\n});'],
    ] as const) {
      const parsed = parseChain(text, lang);
      expect(parsed.ok, lang).toBe(true);
      if (!parsed.ok) continue;
      const statement = parsed.ast.statements[0];
      expect(statement.kind).toBe("expression");
      if (statement.kind !== "expression" || statement.expr.kind !== "chain") return;
      expect(statement.expr.receiver).toBe("c");
      const lambda = statement.expr.calls[0].args[1];
      expect(lambda.kind).toBe("lambda");
      expect(statement.expr.calls[0].endLine).toBe(2);
    }
  });
});

/** a default definition name: snake_case in Python, lowerCamel elsewhere. */
const symbol = (lang: string, camel: string) => lang === "python" ? camel.replace(/[A-Z]/g, (c) => `_${c.toLowerCase()}`) : camel;

describe("paths and runs", () => {
  // a path is driven and a command or another auto is run with `.then`; each verb names the other.
  it.each(["java", "python", "cpp"] as const)("drives only a path and runs only a command or an auto in %s", (lang) => {
    const text = autoText(lang);
    const collectBalls = symbol(lang, "collectBalls"), backOutAuto = symbol(lang, "backOutAuto");
    const pathRun = text.replace(`.drive(${collectBalls})`, `.then(${collectBalls})`);
    const parsed = parseAutoCode(pathRun, lang, autoCtx);
    expect(parsed).toMatchObject({ ok: false, line: lineOf(pathRun, `.then(${collectBalls})`) });
    if (!parsed.ok) expect(parsed.message).toBe("`.then(...)` runs a command or an auto. Drive a path with `.drive(...)`.");

    const autoDrive = text.replace(`.then(${backOutAuto})`, `.drive(${backOutAuto})`);
    const driven = parseAutoCode(autoDrive, lang, autoCtx);
    expect(driven).toMatchObject({ ok: false, line: lineOf(autoDrive, `.drive(${backOutAuto})`) });
    if (!driven.ok) expect(driven.message).toBe("`.drive(...)` drives a path. Run a command or an auto with `.then(...)`.");
  });

  it.each([
    ["java", "Setlist depotSweep = Setlist.named();", "`Setlist.named` takes 1 argument, its name, not 0."],
    ["python", "depotSweep = (Setlist.named(\"A\", \"B\"))", "`Setlist.named` takes 1 argument, its name, not 2."],
    ["cpp", "auto depotSweep = tempo::Setlist::named(3);", "The Setlist name should be a quoted string, not 3."],
  ] as const)("reads the Setlist's name from its named factory in %s", (lang, text, message) => {
    const parsed = parseAutoCode(text, lang, { ...autoCtx, current: DEPOT_SWEEP });
    expect(parsed).toMatchObject({ ok: false, line: 0, message });
  });

});

// a static sequence call, a one-argument `.run(` step and `Step.of` each get an
// editable error that names the call to write.
describe("calls the Setlist API does not have", () => {
  it.each([
    ["java", "Setlist depotSweep = Setlist.sequence(\"Depot Sweep\")\n    .then(depotRun);",
      "Setlist has no static sequence factory; create one with `Setlist.named(\"Depot Sweep\")`."],
    ["python", "depotSweep = (Setlist.sequence(\"Depot Sweep\")\n    .then(depotRun))",
      "Setlist has no static sequence factory; create one with `Setlist.named(\"Depot Sweep\")`."],
    ["cpp", "auto depotSweep = tempo::Setlist::sequence(\"Depot Sweep\");\ndepotSweep.then(depotRun);",
      "Setlist has no static sequence factory; create one with `tempo::Setlist::named(\"Depot Sweep\")`."],
  ] as const)("suggests the named factory for a static sequence call in %s", (lang, text, message) => {
    const parsed = parseAutoCode(text, lang, { ...autoCtx, current: DEPOT_SWEEP });
    expect(parsed).toEqual({ ok: false, line: 0, message });
  });

  it.each(["java", "python", "cpp"] as const)("names then for a one-argument run step in %s", (lang) => {
    const backOutAuto = symbol(lang, "backOutAuto");
    const text = autoText(lang).replace(`.then(${backOutAuto})`, `.run(${backOutAuto})`);
    const parsed = parseAutoCode(text, lang, autoCtx);
    expect(parsed).toEqual({
      ok: false, line: lineOf(text, `.run(${backOutAuto})`),
      message: "`.run(` was renamed to `.then(`; write `.then(...)`.",
    });
  });

  it("asks for a grouped command without Step.of", () => {
    const text = autoText("java").replace(/(\.parallel\(\s*)shootCommand,/, "$1Step.of(shootCommand),");
    const parsed = parseAutoCode(text, "java", autoCtx);
    expect(parsed).toEqual({
      ok: false, line: lineOf(text, "Step.of(shootCommand)"),
      message: "`Step.of` is not part of the API; pass the command directly.",
    });
  });
});

describe("unsupported constructs", () => {
  it("names the Setlist calls it knows, and leaves the code editable", () => {
    const text = autoText("java").replace(".wait(Seconds.of(0.5))", ".foo(0.5)");
    const parsed = parseAutoCode(text, "java", autoCtx);
    expect(parsed).toEqual({
      ok: false, line: lineOf(text, ".foo(0.5)"),
      message: "The editor doesn't understand `.foo(` here. It knows: .drive, .to, .then, .sequence, .parallel, .race, .deadline, .wait, .when, .otherwise.",
    });
  });

  it("names the leg options it knows, in the language's own spelling", () => {
    const text = pathText("python").replace(".to(4.7, 5.05, -0.7)", ".to(4.7, 5.05, -0.7)\n        .wiggle(2)");
    const parsed = parsePathCode(text, "python", { current: DEPOT_RUN, effects: EFFECTS });
    expect(parsed).toMatchObject({ ok: false, unsupported: true, line: lineOf(text, ".wiggle(2)") });
    if (parsed.ok) return;
    expect(parsed.message).toMatch(/^The editor doesn't understand `\.wiggle\(` here\. It knows: \.to, \.control, \.speed, \.limits, \.curve, \.extension, \.rotation_target, \.aim_target, \.stay_within/);
  });

  it.each(["java", "python", "cpp"] as const)("refuses a second keep-in region on one leg in %s, which Composer adds to the first", (lang) => {
    const stay = lang === "java" ? ".stayWithin" : ".stay_within";
    const region = lang === "cpp" ? "tempo::Region::" : "Region.";
    const to = lang === "java" ? ".to(4.7, 5.05, new Rotation2d(-0.7))" : ".to(4.7, 5.05, -0.7)";
    const second = `${stay}(${region}circle(4, 5, 2))`;
    const text = pathText(lang).replace(to, `${to}\n        ${stay}(${region}rectangle(0, 0, 8, 8))\n        ${second}`);
    expect(text).toContain(second);
    expect(parsePathCode(text, lang, { current: DEPOT_RUN, effects: EFFECTS })).toEqual({
      ok: false, unsupported: true, line: lineOf(text, second),
      message: `The path editor keeps one \`${stay}\` region per waypoint, and this waypoint already has one. Keep one of them, or keep this Composer in the robot project.`,
    });
  });
});

beforeEach(() => useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" }));

describe("retired hook calls", () => {
  const retired = (lang: CodeLang) => lang === "java"
    ? [["runAt", "runAt(Condition.progress(0.5), x)", "`.run(condition, command)`"], ["runDuring", "runDuring(x)", "`.run(0, 1, command)`"], ["required", "required()", "`.run(fraction, command)`"]]
    : [["run_at", "run_at(Condition.progress(0.5), x)", "`.run(condition, command)`"], ["run_during", "run_during(x)", "`.run(0, 1, command)`"], ["required", "required()", "`.run(fraction, command)`"]];

  it.each(["java", "python", "cpp"] as const)("names the replacement for each retired hook call on a path in %s", (lang) => {
    for (const [name, call, replacement] of retired(lang)) {
      const text = pathText(lang).replace(/(\.to\([^\n]*\))/, `$1.${call}`);
      const parsed = parsePathCode(text, lang, { current: DEPOT_RUN, effects: EFFECTS });
      expect(parsed).toMatchObject({ ok: false, line: lineOf(text, `.${call}`) });
      if (!parsed.ok) {
        expect(parsed.message).toContain(`\`.${name}(...)\` was removed`);
        expect(parsed.message).toContain(replacement);
      }
    }
  });

  it.each(["java", "python", "cpp"] as const)("names the replacement for each retired hook call in an auto in %s", (lang) => {
    const collectBalls = symbol(lang, "collectBalls");
    for (const [name, call, replacement] of retired(lang)) {
      const text = autoText(lang).replace(`.drive(${collectBalls})`, `.drive(${collectBalls}).${call}`);
      const parsed = parseAutoCode(text, lang, autoCtx);
      expect(parsed).toMatchObject({ ok: false, line: lineOf(text, `.${call}`) });
      if (!parsed.ok) {
        expect(parsed.message).toContain(`\`.${name}(...)\` was removed`);
        expect(parsed.message).toContain(replacement);
      }
    }
  });
});
