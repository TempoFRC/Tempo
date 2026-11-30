// A step that runs a command Library does not have is kept as code only: read
// from Java, Python and C++, written back as it was, and pointed at a Library
// command once one is added for it.
import { describe, expect, it } from "vitest";
import { generateRoutineSource } from "./codegen";
import { authoredRegion } from "./emit";
import { parseAutoCode, type AutoParseContext } from "./lowerSetlist";
import type { AutoCodegenLookup } from "./autoIr";
import type { CodeLang } from "./types";
import { AUTOS, COLLECT_BALLS, COMMANDS } from "./testFixtures";
import { buildSensorLookup } from "../features/bindings/sensorLookup";
import { codeOnlyOf, migrateSetlistTree, type SetlistNode } from "../features/autos/tree";
import type { AutoProject, PathProject } from "../workspace/projectStore";

const PATHS: Record<string, PathProject> = { [COLLECT_BALLS.id]: COLLECT_BALLS };
const SENSORS = buildSensorLookup([{ id: "note", label: "Has note", codeRefs: { java: "hasNote()", python: "has_note", cpp: "hasNote" } }]);
const LOOKUP: AutoCodegenLookup = { composer: (id) => PATHS[id], setlist: (id) => AUTOS[id], namedCommands: COMMANDS, sensors: SENSORS };

const auto = (children: SetlistNode[]): AutoProject => ({
  id: "two-note", name: "Two Note", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "root", type: "sequence", children },
});
const ctx = (current: AutoProject): AutoParseContext => ({ current, paths: PATHS, autos: AUTOS, commands: COMMANDS, sensors: SENSORS });

function authored(document: AutoProject, lang: CodeLang): string {
  const result = generateRoutineSource(document, lang, LOOKUP);
  if (!result.ok) throw new Error(JSON.stringify(result.issues));
  return authoredRegion(result.value.regions).text;
}

function parsed(text: string, lang: CodeLang, current = auto([])): AutoProject {
  const outcome = parseAutoCode(text, lang, ctx(current));
  if (!outcome.ok) throw new Error(String(outcome.message));
  return outcome.doc;
}

/** the steps of an auto with their ids dropped, as the code says them. */
function steps(document: AutoProject): unknown {
  const strip = (node: SetlistNode): unknown => {
    const { id: _id, ...rest } = node as SetlistNode & Record<string, unknown>;
    if (node.kind === "group") return { ...rest, children: node.children.map(strip) };
    if (node.kind === "check") return { ...rest, yes: node.yes && strip(node.yes), no: node.no && strip(node.no) };
    return rest;
  };
  return (strip(document.root) as { children: unknown }).children;
}

const code = (lang: CodeLang, text: string) => ({ kind: "command" as const, commandId: "", code: { lang, text } });

describe("steps that run a command Library lacks", () => {
  it("reads Java fields and methods Library lacks as code only, and writes them back as they were", () => {
    const text = [
      "Setlist twoNote = Setlist.named(\"Two Note\")",
      "    .drive(collectBalls)",
      "    .then(spinUp)",
      "    .parallel(",
      "        aimCommand,",
      "        feed())",
      "    .when(() -> hasNote(), spinUp)",
      "    .otherwise(aimCommand);",
    ].join("\n");
    const doc = parsed(text, "java");
    expect(steps(doc)).toEqual([
      { kind: "composer", composerId: COLLECT_BALLS.id },
      code("java", "spinUp"),
      { kind: "group", type: "parallel", children: [{ kind: "command", commandId: "cmd-aim" }, code("java", "feed()")] },
      { kind: "check", condition: { kind: "sensor", sensorId: "note" }, yes: code("java", "spinUp"), no: { kind: "command", commandId: "cmd-aim" } },
    ]);
    expect(authored(doc, "java")).toBe(text);
  });

  it("reads Python names and calls Library lacks as code only, and writes them back as they were", () => {
    const text = [
      "two_note = (Setlist.named(\"Two Note\")",
      "    .then(spin_up)",
      "    .deadline(",
      "        feed(),",
      "        aim_command))",
    ].join("\n");
    const doc = parsed(text, "python");
    expect(steps(doc)).toEqual([
      code("python", "spin_up"),
      { kind: "group", type: "deadline", children: [code("python", "feed()"), { kind: "command", commandId: "cmd-aim" }] },
    ]);
    expect(authored(doc, "python")).toBe(text);
  });

  it("reads a C++ factory Library lacks as code only, and writes it back as it was", () => {
    const text = [
      "auto twoNote = tempo::Setlist::named(\"Two Note\");",
      "auto spinUpCommand = spinUp();",
      "twoNote.then(std::move(spinUpCommand));",
      "auto feedCommand = feed();",
      "auto aimCommand_2 = makeAimCommand();",
      "twoNote.race(",
      "    std::move(feedCommand),",
      "    std::move(aimCommand_2));",
    ].join("\n");
    const doc = parsed(text, "cpp");
    expect(steps(doc)).toEqual([
      code("cpp", "spinUp"),
      { kind: "group", type: "race", children: [code("cpp", "feed"), { kind: "command", commandId: "cmd-aim" }] },
    ]);
    expect(authored(doc, "cpp")).toBe(text);
  });

  it("keeps a code-only step's place, id and estimate when the code is read again", () => {
    const current = auto([{ kind: "command", id: "s", commandId: "", code: { lang: "java", text: "spinUp" }, estDurationS: 1.5 }]);
    const doc = parsed(authored(current, "java"), "java", current);
    expect(doc.root).toEqual(current.root);
  });

  it("still refuses an unknown name where a path goes, a C++ name with no factory call, a sensor and a keyword", () => {
    const refuse = (text: string, lang: CodeLang, message: RegExp) => {
      const outcome = parseAutoCode(text, lang, ctx(auto([])));
      expect(outcome.ok, text).toBe(false);
      if (!outcome.ok) expect(String(outcome.message)).toMatch(message);
    };
    refuse("Setlist twoNote = Setlist.named(\"Two Note\")\n    .drive(spinUp);", "java", /No path, auto, or command is named spinUp/);
    refuse("Setlist twoNote = Setlist.named(\"Two Note\")\n    .sequence(Step.drive(spinUp));", "java", /No path, auto, or command is named spinUp/);
    refuse("auto twoNote = tempo::Setlist::named(\"Two Note\");\ntwoNote.then(spinUp);", "cpp", /No path, auto, or command is named spinUp/);
    refuse("two_note = (Setlist.named(\"Two Note\")\n    .then(has_note))", "python", /No path, auto, or command is named has_note/);
    refuse("Setlist twoNote = Setlist.named(\"Two Note\")\n    .then(this);", "java", /./);
  });

  it("writes a code-only step only in the language it was read from", () => {
    const doc = auto([{ kind: "command", id: "s", commandId: "", code: { lang: "java", text: "spinUp" } }]);
    const python = generateRoutineSource(doc, "python", LOOKUP);
    expect(python.ok).toBe(false);
    if (!python.ok) {
      expect(python.issues.map((issue) => issue.code)).toContain("code_only_language");
      expect(String(python.issues.find((issue) => issue.code === "code_only_language")!.message))
        .toBe("spinUp is robot code in Java. Add it to Library to write this step in Python.");
    }
  });

  it("stores a code-only step and drops a malformed one's code", () => {
    const stored = { kind: "group", id: "root", type: "sequence", children: [
      { kind: "command", id: "a", commandId: "", code: { lang: "java", text: "spinUp()" } },
      { kind: "command", id: "b", commandId: "", code: { lang: "cpp", text: "spinUp()" } },
      { kind: "command", id: "c", commandId: "", code: { lang: "java", text: "drive.spinUp" } },
      { kind: "command", id: "d", commandId: "cmd-aim", code: { lang: "java", text: "spinUp" } },
    ] };
    const loaded = migrateSetlistTree(stored).root as Extract<SetlistNode, { kind: "group" }>;
    expect(loaded.children).toEqual([
      { kind: "command", id: "a", commandId: "", code: { lang: "java", text: "spinUp()" } },
      { kind: "command", id: "b", commandId: "" },
      { kind: "command", id: "c", commandId: "" },
      { kind: "command", id: "d", commandId: "cmd-aim" },
    ]);
  });

  it("runs the Library command that names its code, written in every language, and code only again without it", () => {
    const doc = auto([{ kind: "command", id: "s", commandId: "", code: { lang: "java", text: "aimCommand" } }]);
    expect(codeOnlyOf(doc.root.children[0], Object.values(COMMANDS.byId))).toBeNull();
    expect(authored(doc, "java")).toContain(".then(aimCommand)");
    expect(authored(doc, "python")).toContain(".then(aim_command)");
    expect(authored(doc, "cpp")).toContain("makeAimCommand()");
    const spin = auto([{ kind: "command", id: "s", commandId: "", code: { lang: "java", text: "spinUp" } }]);
    expect(codeOnlyOf(spin.root.children[0], Object.values(COMMANDS.byId))).toEqual({ lang: "java", text: "spinUp" });
  });
});

describe("names the file defines", () => {
  it("never reads another definition's Setlist as code only", () => {
    const text = "Setlist twoNote = Setlist.named(\"Two Note\")\n    .then(sequence1);";
    const outcome = parseAutoCode(text, "java", { ...ctx(auto([])), defined: new Set(["sequence1", "twoNote"]) });
    expect(outcome.ok).toBe(false);
    if (!outcome.ok) expect(String(outcome.message)).toMatch(/No path, auto, or command is named sequence1/);
  });
});

describe("a code-only step Library now names", () => {
  it("reads back as the same step, keeping its code", () => {
    const current = auto([{ kind: "command", id: "s", commandId: "", code: { lang: "java", text: "aimCommand" } }]);
    expect(parsed(authored(current, "java"), "java", current).root).toEqual(current.root);
  });
});

describe("a code-only step Library now names, moved in the code", () => {
  it("keeps its code after another step is put before it", () => {
    const current = auto([{ kind: "command", id: "s", commandId: "", code: { lang: "java", text: "aimCommand" } }]);
    const text = authored(current, "java").replace(".then(aimCommand)", ".wait(Seconds.of(1))\n    .then(aimCommand)");
    const steps = parsed(text, "java", current).root.children;
    expect(steps[1]).toMatchObject({ kind: "command", commandId: "", code: { lang: "java", text: "aimCommand" } });
  });
});

describe("code-only steps and picks of the same command", () => {
  it("keeps a pick of the command a pick, and the code-only step's code, read from another language", () => {
    const current = auto([
      { kind: "command", id: "s", commandId: "", code: { lang: "java", text: "aimCommand" } },
      { kind: "command", id: "p", commandId: "cmd-aim" },
    ]);
    expect(parsed(authored(current, "python"), "python", current).root).toEqual(current.root);
  });
});
