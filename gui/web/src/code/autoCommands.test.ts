import { QuantityError, formatQuantityText, SI_UNITS } from "../units/measurements";
// a drive's own commands, `.at(n)`, a Check as `.when(...).otherwise(...)`
// and a One after another group as `.sequence(...)`, written and read back in
// Java, Python and C++. Reading code refuses what the Setlist bindings refuse
// as a call is written, in the words of tests/fixtures/api/setlistMessages.json.
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import { generateRoutineSource } from "./codegen";
import { parseAutoCode, type AutoParseContext } from "./lowerSetlist";
import { authoredRegion } from "./emit";
import type { AutoCodegenLookup } from "./autoIr";
import type { CodeLang } from "./types";
import { buildSensorLookup } from "../features/bindings/sensorLookup";
import type { AutoProject, PathProject } from "../workspace/projectStore";
import type { SetlistNode } from "../features/autos/tree";
import { AUTOS, BACK_OUT, COLLECT_BALLS, COMMANDS, FEATURED } from "./testFixtures";
import { repoRoot } from "../test/paths";
import { validateAuto } from "../features/autos/validate";
import { cppCommandHandles } from "../features/bindings/cppNames";
import { buildNamedCommandLookup, type NamedCommandLookup } from "../features/bindings/commandLookup";

const LANGS = ["java", "python", "cpp"] as const;

/** Depot Run with an id on every waypoint: legs 1 and 2 end at d1 and d2. */
const DEPOT: PathProject = {
  id: "depot", name: "Depot", createdAt: 0, updatedAt: 0, thumb: null, resetOdometry: true,
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
  waypoints: [
    { id: "d0", x: 1.55, y: 6.7, heading: { fixedRad: 0 } },
    { id: "d1", x: 3.45, y: 6.65, heading: { fixedRad: 0 } },
    { id: "d2", x: 4.7, y: 5.05, heading: { fixedRad: -0.7 } },
  ],
};
const PATHS: Record<string, PathProject> = { depot: DEPOT, [COLLECT_BALLS.id]: COLLECT_BALLS, [BACK_OUT.id]: BACK_OUT, featured: FEATURED };
const SENSORS = buildSensorLookup([
  { id: "note", label: "Has note", codeRefs: { java: "hasNote()", python: "has_note", cpp: "hasNote" } },
  { id: "beam", label: "Beam", codeRefs: { java: "beamBroken", python: "beam_broken", cpp: "beamBroken" } },
]);
const LOOKUP: AutoCodegenLookup = { composer: (id) => PATHS[id], setlist: (id) => AUTOS[id], namedCommands: COMMANDS, sensors: SENSORS };

const auto = (children: SetlistNode[], name = "Two Note"): AutoProject => ({
  id: "two-note", name, createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "root", type: "sequence", children },
});

/** every phase, whole run and legs, a check with both sides, and a sequence. */
const ALL = auto([
  { kind: "composer", id: "d1", composerId: "depot", commands: [
    { id: "r1", phase: "before", commandId: "cmd-aim" },
    { id: "r2", phase: "during", commandId: "cmd-intake" },
    { id: "r3", phase: "at", at: { kind: "matchTime", seconds: 5 }, commandId: "cmd-shoot" },
    { id: "r4", phase: "at", at: { kind: "sensor", sensorId: "beam" }, commandId: "cmd-aim" },
    { id: "r5", phase: "endWhen", untilSensor: "note" },
    { id: "r6", phase: "giveUpAfter", seconds: 4 },
    { id: "r7", phase: "onFailure", commandId: "cmd-deploy" },
    { id: "r8", leg: "d1", phase: "after", commandId: "cmd-shoot" },
    { id: "r9", leg: "d2", phase: "before", commandId: "cmd-deploy" },
    { id: "r10", leg: "d2", phase: "at", at: { kind: "progress", fraction: 0.75 }, commandId: "cmd-intake" },
    { id: "r11", leg: "d2", phase: "endWhen", until: "hopperFull" },
    { id: "r12", leg: "d2", phase: "giveUpAfter", seconds: 1.5 },
  ] },
  { kind: "check", id: "k1", condition: { kind: "sensor", sensorId: "note" },
    yes: { kind: "composer", id: "y1", composerId: COLLECT_BALLS.id, commands: [{ id: "r13", phase: "during", commandId: "cmd-shoot" }] },
    no: { kind: "command", id: "n1", commandId: "cmd-aim" } },
  { kind: "check", id: "k2", condition: { kind: "matchTime", seconds: 12 },
    yes: { kind: "setlist", id: "y2", setlistId: "back-out-auto" }, no: null },
  { kind: "group", id: "g1", type: "sequence", children: [
    { kind: "command", id: "s1", commandId: "cmd-aim" },
    { kind: "composer", id: "s2", composerId: BACK_OUT.id, commands: [{ id: "r14", leg: "back-out-w1", phase: "before", commandId: "cmd-aim" }] },
  ] },
  { kind: "group", id: "g2", type: "parallel", children: [
    { kind: "composer", id: "p1", composerId: "featured", commands: [{ id: "r15", leg: "wp-3", phase: "during", commandId: "cmd-intake" }] },
    { kind: "command", id: "p2", commandId: "cmd-shoot" },
  ] },
]);

// Back Out has no waypoint ids; give it some for the leg command above.
PATHS[BACK_OUT.id] = { ...BACK_OUT, waypoints: BACK_OUT.waypoints.map((waypoint, index) => ({ ...waypoint, id: `back-out-w${index}` })) };

function authored(document: AutoProject, lang: CodeLang): string {
  const result = generateRoutineSource(document, lang, LOOKUP);
  if (!result.ok) throw new Error(JSON.stringify(result.issues));
  return authoredRegion(result.value.regions).text;
}

const ctx = (current: AutoProject): AutoParseContext => ({ current, paths: PATHS, autos: AUTOS, commands: COMMANDS, sensors: SENSORS });

describe("writing a run's commands, checks and sequences", () => {
  it("writes Java with each drive's commands under it and a waypoint's under its .at(n)", () => {
    expect(authored(ALL, "java")).toBe([
      "Setlist twoNote = Setlist.named(\"Two Note\")",
      "    .drive(depot)",
      "        .runBefore(aimCommand)",
      "        .run(0, 1, intakeCommand)",
      "        .run(Condition.matchTime(Seconds.of(5)), shootCommand)",
      "        .run(Condition.when(beamBroken), aimCommand)",
      "        .endWhen(() -> hasNote())",
      "        .giveUpAfter(Seconds.of(4))",
      "        .runOnFailure(deployCommand)",
      "        .at(1)",
      "            .runAfter(shootCommand)",
      "        .at(2)",
      "            .runBefore(deployCommand)",
      "            .run(0.75, intakeCommand)",
      "            .endWhen(hopperFull)",
      "            .giveUpAfter(Seconds.of(1.5))",
      "    .when(() -> hasNote(),",
      "        Step.drive(collectBalls)",
      "            .run(0, 1, shootCommand))",
      "    .otherwise(aimCommand)",
      "    .when(Condition.matchTime(Seconds.of(12)), backOutAuto)",
      "    .sequence(",
      "        aimCommand,",
      "        Step.drive(backOut)",
      "            .at(1)",
      "                .runBefore(aimCommand))",
      "    .parallel(",
      "        Step.drive(featuredRoute)",
      "            .at(3)",
      "                .run(0, 1, intakeCommand),",
      "        shootCommand);",
    ].join("\n"));
  });

  it("writes Python in the same shape with snake_case calls", () => {
    expect(authored(ALL, "python")).toBe([
      "two_note = (Setlist.named(\"Two Note\")",
      "    .drive(depot)",
      "        .run_before(aim_command)",
      "        .run(0, 1, intake_command)",
      "        .run(Condition.match_time(5), shoot_command)",
      "        .run(Condition.when(beam_broken), aim_command)",
      "        .end_when(has_note)",
      "        .give_up_after(4)",
      "        .run_on_failure(deploy_command)",
      "        .at(1)",
      "            .run_after(shoot_command)",
      "        .at(2)",
      "            .run_before(deploy_command)",
      "            .run(0.75, intake_command)",
      "            .end_when(hopperFull)",
      "            .give_up_after(1.5)",
      "    .when(has_note,",
      "        Step.drive(collect_balls)",
      "            .run(0, 1, shoot_command))",
      "    .otherwise(aim_command)",
      "    .when(Condition.match_time(12), back_out_auto)",
      "    .sequence(",
      "        aim_command,",
      "        Step.drive(back_out)",
      "            .at(1)",
      "                .run_before(aim_command))",
      "    .parallel(",
      "        Step.drive(featured_route)",
      "            .at(3)",
      "                .run(0, 1, intake_command),",
      "        shoot_command))",
    ].join("\n"));
  });

  it("writes C++ passing the handle robot code owns for each command a run borrows", () => {
    expect(authored(ALL, "cpp")).toBe([
      "auto twoNote = tempo::Setlist::named(\"Two Note\");",
      "twoNote.drive(depot)",
      "    .run_before(Aim)",
      "    .run(0, 1, Intake)",
      "    .run(tempo::Condition::match_time(5), Shoot)",
      "    .run(tempo::Condition::when(beamBroken), Aim)",
      "    .end_when(hasNote)",
      "    .give_up_after(4)",
      "    .run_on_failure(deploy)",
      "    .at(1)",
      "        .run_after(Shoot)",
      "    .at(2)",
      "        .run_before(deploy)",
      "        .run(0.75, Intake)",
      "        .end_when(hopperFull)",
      "        .give_up_after(1.5);",
      "auto aimCommand_2 = makeAimCommand();",
      "twoNote.when(hasNote,",
      "    tempo::Step::drive(collectBalls)",
      "        .run(0, 1, Shoot))",
      "    .otherwise(std::move(aimCommand_2));",
      "twoNote.when(tempo::Condition::match_time(12), backOutAuto);",
      "auto aimCommand_3 = makeAimCommand();",
      "twoNote.sequence(",
      "    std::move(aimCommand_3),",
      "    tempo::Step::drive(backOut)",
      "        .at(1)",
      "            .run_before(Aim));",
      "auto shootCommand_2 = makeShootCommand();",
      "twoNote.parallel(",
      "    tempo::Step::drive(featuredRoute)",
      "        .at(3)",
      "            .run(0, 1, Intake),",
      "    std::move(shootCommand_2));",
    ].join("\n"));
  });

  it("indents a No side's Step.drive chain under its .otherwise(...) in every language", () => {
    const document = auto([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "command", id: "y", commandId: "cmd-aim" },
      no: { kind: "composer", id: "n", composerId: "depot", commands: [{ id: "r", leg: "d1", phase: "before", commandId: "cmd-aim" }] } }]);
    const lines = (lang: CodeLang) => authored(document, lang).split("\n").filter((line) => /otherwise|drive\(depot\)|at\(1\)|run_?[bB]efore/.test(line));
    expect(lines("java")).toEqual(["    .otherwise(", "        Step.drive(depot)", "            .at(1)", "                .runBefore(aimCommand));"]);
    expect(lines("python")).toEqual(["    .otherwise(", "        Step.drive(depot)", "            .at(1)", "                .run_before(aim_command)))"]);
    expect(lines("cpp")).toEqual(["    .otherwise(", "        tempo::Step::drive(depot)", "            .at(1)", "                .run_before(Aim));"]);
    for (const lang of LANGS) {
      const parsed = parseAutoCode(authored(document, lang), lang, ctx(document));
      if (!parsed.ok) throw new QuantityError(parsed.message);
      expect(parsed.doc.root).toEqual(document.root);
    }
  });

  it("writes a side of several steps as a Setlist of them, which reads back as the side's steps, in every language", () => {
    const document = auto([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "group", id: "ys", type: "sequence", children: [
        { kind: "composer", id: "y1", composerId: COLLECT_BALLS.id }, { kind: "command", id: "y2", commandId: "cmd-shoot" }] },
      no: { kind: "group", id: "ns", type: "sequence", children: [
        { kind: "composer", id: "n1", composerId: COLLECT_BALLS.id }, { kind: "wait", id: "n2", seconds: 1 }] } }]);
    expect(authored(document, "java")).toBe([
      "Setlist sequence1 = new Setlist()",
      "    .drive(collectBalls)",
      "    .then(shootCommand);",
      "",
      "// Setlist: \"Two Note: sequence 2\"",
      "",
      "Setlist sequence2 = new Setlist()",
      "    .drive(collectBalls)",
      "    .wait(Seconds.of(1));",
      "",
      "// Setlist: \"Two Note\"",
      "",
      "Setlist twoNote = Setlist.named(\"Two Note\")",
      "    .when(() -> hasNote(), sequence1)",
      "    .otherwise(sequence2);",
    ].join("\n"));
    expect(authored(document, "python").split("\n").slice(-3)).toEqual([
      "two_note = (Setlist.named(\"Two Note\")", "    .when(has_note, sequence_1)", "    .otherwise(sequence_2))"]);
    expect(authored(document, "cpp").split("\n").slice(-3)).toEqual([
      "auto twoNote = tempo::Setlist::named(\"Two Note\");", "twoNote.when(hasNote, sequence1)", "    .otherwise(sequence2);"]);
    // a side's Setlist is a piece of the auto, unnamed, so it never registers as an auto of its own.
    expect(authored(document, "python")).toContain("sequence_1 = (Setlist()\n");
    expect(authored(document, "cpp")).toContain("auto sequence1 = tempo::Setlist();\n");
    // code written while the pieces were named still reads back the same.
    let piece = 0;
    const named = (text: string) => text.replace(/= new Setlist\(\)|= \(Setlist\(\)|= tempo::Setlist\(\)/g, (head) => {
      const name = `"Two Note: sequence ${++piece}"`;
      return head.startsWith("= new") ? `= Setlist.named(${name})` : head.startsWith("= (") ? `= (Setlist.named(${name})` : `= tempo::Setlist::named(${name})`;
    });
    for (const lang of LANGS) {
      for (const text of [authored(document, lang), named(authored(document, lang))]) {
        const parsed = parseAutoCode(text, lang, ctx(document));
        if (!parsed.ok) throw new QuantityError(parsed.message);
        expect(parsed.doc.root).toEqual(document.root);
      }
    }
  });

  it("reads an unnamed Setlist as the auto itself, the last one, as autos left out of the chooser write it", () => {
    const document = auto([{ kind: "wait", id: "w", seconds: 1 }]);
    const code = {
      java: "Setlist twoNote = new Setlist()\n    .wait(Seconds.of(1));",
      python: "two_note = (Setlist()\n    .wait(1))",
      cpp: "auto twoNote = tempo::Setlist();\ntwoNote.wait(units::second_t{1});",
    } as const;
    for (const lang of LANGS) {
      const parsed = parseAutoCode(code[lang], lang, ctx(document));
      if (!parsed.ok) throw new QuantityError(parsed.message);
      expect(parsed.doc.root, lang).toEqual(document.root);
    }
  });

  it("reads a Setlist of one step that is not a path, a command or an auto as a side of that step", () => {
    const document = auto([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "command", id: "y", commandId: "cmd-aim" },
      no: { kind: "group", id: "ns", type: "sequence", children: [{ kind: "wait", id: "n", seconds: 2 }] } }]);
    for (const lang of LANGS) {
      const code = authored(document, lang);
      expect(code).toMatch(/\.otherwise\(sequence_?1\)/);
      const parsed = parseAutoCode(code, lang, ctx(document));
      if (!parsed.ok) throw new QuantityError(parsed.message);
      expect(parsed.doc.root).toEqual(document.root);
    }
  });

  describe("C++ names", () => {
    const named = (id: string, label: string, cpp: string, name?: string) => ({ id, label, ...(name ? { name } : {}), effect: { kind: "none" as const },
      driveOwnership: "none" as const, codeRefs: { java: `${id}Command`, python: `${id}_command`, cpp } });
    const cppSource = (document: AutoProject, commands: NamedCommandLookup, paths: Record<string, PathProject> = PATHS) =>
      generateRoutineSource(document, "cpp", { ...LOOKUP, composer: (id) => paths[id], namedCommands: commands });
    /** Depot with hooks on its first leg that run each of `events`, and a fallback command when `failCase` is given. */
    const depotWith = (events: string[], failCase?: string): PathProject => ({ ...DEPOT, waypoints: DEPOT.waypoints.map((waypoint, index) => index !== 1 ? waypoint : {
      ...waypoint, events: events.map((name, n) => ({ id: `e${n}`, name, phase: "during" as const })),
      ...(failCase ? { failCase: { timeoutSec: 2, command: failCase } } : {}),
    }) });
    /** an auto that drives Depot once, running each command after it. */
    const drives = (...commandIds: string[]) => auto([{ kind: "composer", id: "d", composerId: "depot",
      commands: commandIds.map((commandId, index) => ({ id: `r${index}`, phase: "after" as const, commandId })) }]);
    /** the Depot Composer a C++ source defines. */
    const depotChain = (source: string) => source.match(/auto depot = [^;]*;/)![0];

    it("pass a command by its label when that is a C++ name, else by the label's words in lowerCamelCase, else by its factory with Handle added", () => {
      const commands = buildNamedCommandLookup([named("a", "Intake", "makeIntake"), named("b", "Deploy intake", "makeDeployIntake"),
        named("c", "Roller", "makeRoller", "intake"), named("d", "class", "makeClass"), named("e", "2 piece", "makeTwoPiece"), named("f", "日本", "makeJapan")]);
      expect(Object.fromEntries(cppCommandHandles(Object.values(commands.byId))))
        .toEqual({ a: "Intake", b: "deployIntake", c: "intake", d: "class2", e: "piece2", f: "makeJapanHandle" });
    });

    it("give a path hook and a drive command of one command one name", () => {
      const commands = buildNamedCommandLookup([named("spin", "Spin up", "makeSpinUp"), named("intake", "Intake", "makeIntake"),
        named("roller", "Roller", "makeRoller", "roll"), named("japan", "日本", "makeJapan")]);
      const result = cppSource(drives("spin", "intake", "roller", "japan"), commands,
        { ...PATHS, depot: depotWith(["Spin up", "Intake", "roll", "日本"], "Spin up") });
      if (!result.ok) throw new Error(JSON.stringify(result.issues));
      const hooks = depotChain(result.value.source);
      const setlist = authoredRegion(result.value.regions).text;
      for (const handle of ["spinUp", "Intake", "roll", "makeJapanHandle"]) {
        expect(hooks).toContain(`.run(0, 1, ${handle})`);
        expect(setlist).toContain(`.run_after(${handle})`);
      }
      expect(hooks).toContain(".run_on_failure(spinUp)");
    });

    it("number a later command's handle past earlier commands' handles and factories, and read each back to its own command", () => {
      const commands = buildNamedCommandLookup([named("a", "Spin up", "makeSpinUp"), named("b", "spin-up", "makeSpinUpFast"),
        named("c", "Intake arm", "intake"), named("d", "intake", "makeIntake"), named("e", "Intake arm", "makeIntakeArm"), named("f", "stow", "stow")]);
      const document = auto([
        { kind: "command", id: "s", commandId: "c" },
        { kind: "composer", id: "d", composerId: "depot", commands: ["a", "b", "c", "d", "e", "f"].map((commandId, index) => ({ id: `r${index}`, phase: "during" as const, commandId })) },
      ]);
      const result = cppSource(document, commands, { ...PATHS, depot: depotWith(["spin-up", "intake", "stow"]) });
      if (!result.ok) throw new Error(JSON.stringify(result.issues));
      const text = authoredRegion(result.value.regions).text;
      expect(text).toContain("auto intakeArmCommand = intake();");
      for (const handle of ["spinUp", "spinUp2", "intakeArm", "intake2", "intakeArm2", "stow2"]) expect(text).toContain(`.run(0, 1, ${handle})`);
      for (const handle of ["spinUp2", "intake2", "stow2"]) expect(depotChain(result.value.source)).toContain(`.run(0, 1, ${handle})`);
      const parsed = parseAutoCode(text, "cpp", { ...ctx(document), commands });
      if (!parsed.ok) throw new QuantityError(parsed.message);
      expect(parsed.doc.root).toEqual(document.root);
    });

    it("refuse a later command's factory that is an earlier command's handle, and a factory two commands share, naming both", () => {
      const commands = buildNamedCommandLookup([named("a", "Spin up", "makeSpinUp"), named("b", "Shooter", "spinUp"),
        named("c", "Intake", "makeIntake"), named("d", "Intake arm", "makeIntake")]);
      const issues = (document: AutoProject, paths?: Record<string, PathProject>) => {
        const result = cppSource(document, commands, paths);
        return result.ok ? [] : result.issues.map(({ code, message }) => ({ code, message }));
      };
      const conflict = (first: string, second: string, name: string) => [{ code: "cpp_name_conflict",
        message: `${first} and ${second} are both written as \`${name}\` in C++, and robot code can declare the name once. Rename one of them, or its C++ factory, in Commands.` }];
      const handleAndFactory = auto([{ kind: "command", id: "s", commandId: "b" },
        { kind: "composer", id: "d", composerId: "depot", commands: [{ id: "r", phase: "during", commandId: "a" }] }]);
      const hookAndFactory = auto([{ kind: "command", id: "s", commandId: "b" }, { kind: "composer", id: "d", composerId: "depot" }]);
      const sharedFactory = auto([{ kind: "command", id: "s1", commandId: "c" }, { kind: "command", id: "s2", commandId: "d" }]);
      expect(issues(handleAndFactory)).toEqual(conflict("Spin up", "Shooter", "spinUp"));
      expect(issues(hookAndFactory, { ...PATHS, depot: depotWith(["Spin up"]) })).toEqual(conflict("Spin up", "Shooter", "spinUp"));
      expect(issues(sharedFactory)).toEqual(conflict("Intake", "Intake arm", "makeIntake"));
      // either name alone is written once.
      expect(issues(drives("a", "c", "d"))).toEqual([]);
      for (const document of [handleAndFactory, sharedFactory]) {
        expect(generateRoutineSource(document, "java", { ...LOOKUP, namedCommands: commands }).ok).toBe(true);
      }
    });

    it("keep a handle off a sensor's C++ name, and refuse a factory that is one, naming both", () => {
      // the sensor Has note is hasNote in C++ (SENSORS above).
      const commands = buildNamedCommandLookup([named("spin", "Has note!", "makeSpin"), named("roller", "Roller", "hasNote")]);
      expect(Object.fromEntries(cppCommandHandles(Object.values(commands.byId), ["hasNote", "beamBroken"]))).toEqual({ spin: "hasNote2", roller: "Roller" });
      const document = auto([{ kind: "composer", id: "d", composerId: "depot", commands: [
        { id: "r1", phase: "during", commandId: "spin" }, { id: "r2", phase: "endWhen", untilSensor: "note" },
      ] }]);
      const result = cppSource(document, commands);
      if (!result.ok) throw new Error(JSON.stringify(result.issues));
      const text = authoredRegion(result.value.regions).text;
      expect(text).toContain(".run(0, 1, hasNote2)");
      expect(text).toContain(".end_when(hasNote)");
      const parsed = parseAutoCode(text, "cpp", { ...ctx(document), commands });
      if (!parsed.ok) throw new QuantityError(parsed.message);
      expect(parsed.doc.root).toEqual(document.root);
      const factory = cppSource(auto([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
        yes: { kind: "command", id: "y", commandId: "roller" }, no: null }]), commands);
      expect(factory).toMatchObject({ ok: false });
      if (!factory.ok) {
        expect(factory.issues).toMatchObject([{ code: "cpp_name_conflict", ownerId: "note", path: "sensors.note.codeRefs.cpp",
          message: "The sensor Has note and Roller are both written as `hasNote` in C++, and robot code can declare the name once. Rename one of them, or Roller's C++ factory, in Commands & Sensors." }]);
      }
      // either name alone is written once.
      expect(cppSource(auto([{ kind: "command", id: "s", commandId: "roller" }]), commands).ok).toBe(true);
    });

    it("refuse a hook on a driven path that runs no command but takes a command's handle", () => {
      const commands = buildNamedCommandLookup([named("spin", "Spin up", "makeSpinUp")]);
      const result = cppSource(drives(), commands, { ...PATHS, depot: depotWith(["spinUp"]) });
      expect(result).toMatchObject({ ok: false });
      if (!result.ok) expect(result.issues.map(({ code, message }) => ({ code, message }))).toEqual([{ code: "cpp-name-conflict",
        message: "Depot: Waypoint 1: The event command 'spinUp' is not a command in Commands, and it is the name C++ passes Spin up by. Pick Spin up for it, or rename it." }]);
      expect(generateRoutineSource(drives(), "java", { ...LOOKUP, composer: (id) => ({ ...PATHS, depot: depotWith(["spinUp"]) })[id], namedCommands: commands }).ok).toBe(true);
    });

    it("read a handle back to the one command it names, and list the handles when no command has it", () => {
      const commands = buildNamedCommandLookup([named("a", "Intake", "makeA"), named("b", "Intake", "makeB"), named("c", "Spin up", "makeC")]);
      const read = (handle: string) => parseAutoCode(`auto twoNote = tempo::Setlist::named("Two Note");\ntwoNote.drive(depot).run(0, 1, ${handle});`, "cpp",
        { ...ctx(auto([])), commands });
      const commandOf = (handle: string) => {
        const parsed = read(handle);
        if (!parsed.ok) throw new QuantityError(parsed.message);
        const step = parsed.doc.root.children[0];
        return step.kind === "composer" ? step.commands?.[0].commandId : undefined;
      };
      expect([commandOf("Intake"), commandOf("Intake2"), commandOf("spinUp")]).toEqual(["a", "b", "c"]);
      expect(read("makeA")).toMatchObject({ ok: false, message: "No command handle is named makeA. Command handles in this project: Intake, Intake2, spinUp." });
    });

    it("write Java and Python by each command's own code name, and keep C++ handles out of their variable names", () => {
      const commands = buildNamedCommandLookup([named("spin", "Spin up", "makeSpinUp")]);
      const spinPath: PathProject = { ...DEPOT, id: "spin-path", name: "Spin up" };
      const paths = { ...PATHS, [spinPath.id]: spinPath };
      const document = auto([{ kind: "composer", id: "d", composerId: spinPath.id, commands: [{ id: "r", phase: "during", commandId: "spin" }] }]);
      const lookup: AutoCodegenLookup = { ...LOOKUP, composer: (id) => paths[id], namedCommands: commands };
      const source = (lang: CodeLang) => {
        const result = generateRoutineSource(document, lang, lookup);
        if (!result.ok) throw new Error(JSON.stringify(result.issues));
        return result.value;
      };
      expect(source("java").source).toContain("Composer spinUp = Composer\n");
      expect(authoredRegion(source("java").regions).text).toBe("Setlist twoNote = Setlist.named(\"Two Note\")\n    .drive(spinUp)\n        .run(0, 1, spinCommand);");
      expect(source("python").source).toContain("spin_up = (Composer\n");
      expect(authoredRegion(source("python").regions).text).toBe("two_note = (Setlist.named(\"Two Note\")\n    .drive(spin_up)\n        .run(0, 1, spin_command))");
      // robot code declares the handle spinUp, so the C++ Composer takes the next name.
      expect(source("cpp").source).toContain("auto spinUp_2 = tempo::Composer\n");
      expect(authoredRegion(source("cpp").regions).text).toBe("auto twoNote = tempo::Setlist::named(\"Two Note\");\ntwoNote.drive(spinUp_2)\n    .run(0, 1, spinUp);");
      for (const lang of LANGS) {
        const parsed = parseAutoCode(authoredRegion(source(lang).regions).text, lang, { ...ctx(document), paths, commands });
        if (!parsed.ok) throw new QuantityError(parsed.message);
        expect(parsed.doc.root).toEqual(document.root);
      }
    });
  });

  it("imports Step only for a group member or a check side with commands of its own", () => {
    const plain = auto([{ kind: "composer", id: "d", composerId: "depot", commands: [{ id: "r", phase: "during", commandId: "cmd-aim" }] }]);
    for (const [document, step] of [[ALL, true], [plain, false]] as const) {
      const java = generateRoutineSource(document, "java", LOOKUP);
      const python = generateRoutineSource(document, "python", LOOKUP);
      if (!java.ok || !python.ok) throw new Error("did not emit");
      expect(java.value.source.includes("import com.tempo.wpi.Step;")).toBe(step);
      expect(python.value.source.includes("from tempo.wpi import Setlist, Step")).toBe(step);
    }
  });

  it("maps each drive step, check and side to its lines", () => {
    const result = generateRoutineSource(ALL, "java", LOOKUP);
    if (!result.ok) throw new Error("did not emit");
    const lines = authoredRegion(result.value.regions).lines!;
    expect(lines.d1).toEqual({ from: 1, to: 15 });
    expect(lines.k1).toEqual({ from: 16, to: 19 });
    expect(lines.y1).toEqual({ from: 17, to: 18 });
    expect(lines.n1).toEqual({ from: 19, to: 19 });
    expect(lines.g1).toEqual({ from: 21, to: 25 });
    expect(lines.s2).toEqual({ from: 23, to: 25 });
    expect(lines.p1).toEqual({ from: 27, to: 29 });
  });

  it("writes a One after another group of two steps that run something as .sequence, and any other straight in", () => {
    const seq = (id: string, children: SetlistNode[]): SetlistNode => ({ kind: "group", id, type: "sequence", children });
    const aim: SetlistNode = { kind: "command", id: "a", commandId: "cmd-aim" };
    const shoot: SetlistNode = { kind: "command", id: "s", commandId: "cmd-shoot" };
    const written = (children: SetlistNode[]) => authored(auto(children), "java").split("\n").slice(1).join("\n");
    expect(written([seq("g", [aim, shoot])])).toBe("    .sequence(\n        aimCommand,\n        shootCommand);");
    // an empty member runs nothing, so it is left out, and one member left is written straight in.
    expect(written([seq("g", [aim, seq("e", []), shoot])])).toBe("    .sequence(\n        aimCommand,\n        shootCommand);");
    expect(written([seq("g", [aim, seq("e", [])])])).toBe("    .then(aimCommand);");
    expect(validateAuto(auto([seq("g", [aim, seq("e", [])])]).root, {
      hostSetlistId: "two-note", composerRoute: () => undefined, setlistRoot: () => undefined, namedCommands: COMMANDS, language: "java",
    })).toEqual([]);
  });

  it("stops export at a leg the path no longer has", () => {
    const lost = auto([{ kind: "composer", id: "d", composerId: "depot", commands: [{ id: "r", leg: "gone", phase: "during", commandId: "cmd-aim" }] }]);
    const result = generateRoutineSource(lost, "java", LOOKUP);
    expect(result.ok).toBe(false);
    if (!result.ok) expect(result.issues.map((issue) => issue.code)).toContain("missing_leg");
  });
});

describe("reading them back", () => {
  it.each(LANGS)("gives back the same auto and the same code in %s", (lang) => {
    const text = authored(ALL, lang);
    const parsed = parseAutoCode(text, lang, ctx(ALL));
    if (!parsed.ok) throw new Error(`${parsed.line}: ${parsed.message}`);
    expect(parsed.doc.root).toEqual(ALL.root);
    expect(authored(parsed.doc, lang)).toBe(text);
  });

  it.each(LANGS)("reads a window back and writes it again, in %s", (lang) => {
    const windowed = auto([{ kind: "composer", id: "d", composerId: "depot", commands: [
      { id: "w1", phase: "during", commandId: "cmd-intake", from: 0.2, to: 0.8 },
      { id: "w2", leg: "d2", phase: "during", commandId: "cmd-aim", from: 0.25 },
    ] }]);
    const text = authored(windowed, lang);
    const [intake, aim] = lang === "java" ? ["intakeCommand", "aimCommand"]
      : lang === "python" ? ["intake_command", "aim_command"] : ["Intake", "Aim"];
    expect(text).toContain(`.run(0.2, 0.8, ${intake})`);
    expect(text).toContain(`.run(0.25, 1, ${aim})`);
    const parsed = parseAutoCode(text, lang, ctx(windowed));
    if (!parsed.ok) throw new QuantityError(parsed.message);
    expect(parsed.doc.root).toEqual(windowed.root);
    // an edit in code reads into the stored window, and writes back as edited.
    const edited = parseAutoCode(text.replace(`.run(0.2, 0.8, ${intake})`, `.run(0.1, 0.6, ${intake})`), lang, ctx(windowed));
    if (!edited.ok) throw new QuantityError(edited.message);
    const commands = (edited.doc.root.children[0] as Extract<SetlistNode, { kind: "composer" }>).commands!;
    expect(commands[0]).toEqual({ id: "w1", phase: "during", commandId: "cmd-intake", from: 0.1, to: 0.6 });
    expect(authored(edited.doc, lang)).toContain(`.run(0.1, 0.6, ${intake})`);
  });

  it.each(LANGS)("writes a window without the command saved to run as it stops, and holds export on it, in %s", (lang) => {
    const stopped = auto([{ kind: "composer", id: "d", composerId: "depot", commands: [
      { id: "w1", phase: "during", commandId: "cmd-intake", from: 0.2, to: 0.8, onEnd: "cmd-shoot" },
      { id: "w2", leg: "d2", phase: "during", commandId: "cmd-aim", onEnd: "gone" },
    ] }]);
    const result = generateRoutineSource(stopped, lang, LOOKUP);
    if (!result.ok) throw new Error(JSON.stringify(result.issues));
    const [intake, aim, shoot] = lang === "java" ? ["intakeCommand", "aimCommand", "shootCommand"]
      : lang === "python" ? ["intake_command", "aim_command", "shoot_command"] : ["Intake", "Aim", "Shoot"];
    // every binding's four-argument run takes two plain actions, never commands.
    expect(result.value.source).toContain(`.run(0.2, 0.8, ${intake})`);
    expect(result.value.source).toContain(`.run(0, 1, ${aim})`);
    expect(result.value.source).not.toMatch(/\.run\([^()]*,[^()]*,[^()]*,[^()]*\)/);
    expect(authored(stopped, lang)).not.toContain(shoot);
    expect(validateAuto(stopped.root, {
      hostSetlistId: stopped.id, composerRoute: () => undefined, setlistRoot: () => undefined, namedCommands: COMMANDS, language: lang,
    }).filter((issue) => issue.code === "stop_command").map((issue) => issue.runCommand)).toEqual(["w1", "w2"]);
  });

  it.each(LANGS)("keeps a stored command to run as a window stops, which the code does not write, in %s", (lang) => {
    const written = auto([{ kind: "composer", id: "d", composerId: "depot", commands: [
      { id: "w1", phase: "during", commandId: "cmd-intake", from: 0.2, to: 0.8 }] }]);
    const stored = auto([{ kind: "composer", id: "d", composerId: "depot", commands: [
      { id: "w1", phase: "during", commandId: "cmd-intake", from: 0.2, to: 0.8, onEnd: "cmd-shoot" }] }]);
    const [intake, aim] = lang === "java" ? ["intakeCommand", "aimCommand"] : lang === "python" ? ["intake_command", "aim_command"] : ["Intake", "Aim"];
    const text = authored(written, lang);
    const commands = (code: string) => {
      const parsed = parseAutoCode(code, lang, ctx(stored));
      if (!parsed.ok) throw new QuantityError(parsed.message);
      return (parsed.doc.root.children[0] as Extract<SetlistNode, { kind: "composer" }>).commands;
    };
    expect(commands(text)).toEqual([{ id: "w1", phase: "during", commandId: "cmd-intake", from: 0.2, to: 0.8, onEnd: "cmd-shoot" }]);
    expect(commands(text.replace(`.run(0.2, 0.8, ${intake})`, `.run(0.1, 0.6, ${intake})`)))
      .toEqual([{ id: "w1", phase: "during", commandId: "cmd-intake", from: 0.1, to: 0.6, onEnd: "cmd-shoot" }]);
    // another command in its place is another window.
    expect(commands(text.replace(`.run(0.2, 0.8, ${intake})`, `.run(0.2, 0.8, ${aim})`)))
      .toEqual([{ id: "w1", phase: "during", commandId: "cmd-aim", from: 0.2, to: 0.8 }]);
  });

  it.each(LANGS)("refuses a window written with two commands and names the call that runs the second at its end, in %s", (lang) => {
    const windowed = auto([{ kind: "composer", id: "d", composerId: "depot", commands: [
      { id: "w1", phase: "during", commandId: "cmd-intake", from: 0.2, to: 0.8 }] }]);
    const [intake, shoot] = lang === "java" ? ["intakeCommand", "shootCommand"]
      : lang === "python" ? ["intake_command", "shoot_command"] : ["Intake", "Shoot"];
    const text = authored(windowed, lang).replace(`.run(0.2, 0.8, ${intake})`, `.run(0.2, 0.8, ${intake}, ${shoot})`);
    expect(text).toContain(`, ${shoot})`);
    const parsed = parseAutoCode(text, lang, ctx(windowed));
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.message).toBe("A run window takes one command: `.run(from, to, command)`. "
      + `Run another as the window ends with its own call, \`.run(0.8, ${shoot})\`.`);
  });

  it("refuses a four-argument run that is not a window", () => {
    const text = authored(auto([{ kind: "composer", id: "d", composerId: "depot", commands: [
      { id: "w1", phase: "during", commandId: "cmd-intake", from: 0.2, to: 0.8 }] }]), "java");
    const parsed = parseAutoCode(text.replace(".run(0.2, 0.8, intakeCommand)", ".run(Condition.matchTime(Seconds.of(1)), 0.8, intakeCommand, shootCommand)"), "java", ctx(auto([])));
    expect(parsed.ok).toBe(false);
  });

  it.each(LANGS)("reads new code into fresh ids in %s", (lang) => {
    const empty = auto([]);
    const parsed = parseAutoCode(authored(ALL, lang), lang, ctx(empty));
    if (!parsed.ok) throw new QuantityError(parsed.message);
    const strip = (node: unknown): unknown => JSON.parse(JSON.stringify(node, (key, value) => key === "id" ? undefined : value));
    expect(strip(parsed.doc.root.children)).toEqual(strip(ALL.root.children));
  });

  it.each(LANGS)("keeps each command's id when code writes the commands in another order than they are stored, in %s", (lang) => {
    const stored = auto([{ kind: "composer", id: "d", composerId: "depot", commands: [
      { id: "leg-during", leg: "d2", phase: "during", commandId: "cmd-intake" },
      { id: "leg-before", leg: "d1", phase: "before", commandId: "cmd-aim" },
      { id: "run-aim", phase: "during", commandId: "cmd-aim" },
      { id: "run-shoot", phase: "during", commandId: "cmd-shoot" },
      { id: "run-end", phase: "endWhen", untilSensor: "beam" },
    ] }]);
    const text = authored(stored, lang);
    const parsed = parseAutoCode(text, lang, ctx(stored));
    if (!parsed.ok) throw new QuantityError(parsed.message);
    const commands = (parsed.doc.root.children[0] as Extract<SetlistNode, { kind: "composer" }>).commands!;
    expect(commands.map((entry) => entry.id)).toEqual(["run-aim", "run-shoot", "run-end", "leg-before", "leg-during"]);
    const [aim, shoot] = lang === "java" ? [".run(0, 1, aimCommand)", ".run(0, 1, shootCommand)"]
      : lang === "python" ? [".run(0, 1, aim_command)", ".run(0, 1, shoot_command)"] : [".run(0, 1, Aim)", ".run(0, 1, Shoot)"];
    const swapped = parseAutoCode(text.replace(aim, "\u0000").replace(shoot, aim).replace("\u0000", shoot), lang, ctx(stored));
    if (!swapped.ok) throw new QuantityError(swapped.message);
    expect((swapped.doc.root.children[0] as Extract<SetlistNode, { kind: "composer" }>).commands!.map((entry) => [entry.id, entry.commandId]))
      .toEqual([["run-shoot", "cmd-shoot"], ["run-aim", "cmd-aim"], ["run-end", undefined], ["leg-before", "cmd-aim"], ["leg-during", "cmd-intake"]]);
  });

  it("keeps a Check side kept from a newer version while the code leaves that side empty, and replaces it with an .otherwise", () => {
    const newer = { kind: "orbit", id: "n", targets: ["depot"] };
    const current = auto([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "command", id: "y", commandId: "cmd-aim" }, no: null, keptSides: { no: newer } }]);
    // the code of the check as it would read with the No side empty, and with a command on it.
    const code = (no: SetlistNode | null) => authored(auto([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "command", id: "y", commandId: "cmd-aim" }, no: no as never }]), "java");
    const read = (text: string) => {
      const parsed = parseAutoCode(text, "java", ctx(current));
      if (!parsed.ok) throw new QuantityError(parsed.message);
      return parsed.doc.root.children[0];
    };
    expect(read(code(null))).toMatchObject({ id: "k", no: null, keptSides: { no: newer } });
    const replaced = read(code({ kind: "command", id: "o", commandId: "cmd-shoot" }));
    expect(replaced).toMatchObject({ id: "k", no: { kind: "command", commandId: "cmd-shoot" } });
    expect(replaced).not.toHaveProperty("keptSides");
  });

  it("reads C++ commands chained in separate statements, a leg visited twice, and Condition.when checks", () => {
    const text = [
      "auto twoNote = tempo::Setlist::named(\"Two Note\");",
      "static auto a = makeAimCommand();",
      "static auto b = makeShootCommand();",
      "twoNote.drive(depot);",
      "twoNote.at(2).run_before(a.get());",
      "twoNote.at(1).run_after(b.get());",
      "twoNote.at(2).end_when(beamBroken);",
      "twoNote.when(tempo::Condition::when(hasNote), depot);",
    ].join("\n");
    const parsed = parseAutoCode(text, "cpp", ctx(auto([])));
    if (!parsed.ok) throw new QuantityError(parsed.message);
    const [drive, check] = parsed.doc.root.children;
    expect(drive).toMatchObject({ kind: "composer", composerId: "depot", commands: [
      { leg: "d2", phase: "before", commandId: "cmd-aim" },
      { leg: "d1", phase: "after", commandId: "cmd-shoot" },
      { leg: "d2", phase: "endWhen", untilSensor: "beam" },
    ] });
    expect(check).toMatchObject({ kind: "check", condition: { kind: "sensor", sensorId: "note" }, yes: { kind: "composer", composerId: "depot" }, no: null });
  });

  it("keeps an end-when name that is no sensor's as a typed name", () => {
    const parsed = parseAutoCode("Setlist twoNote = Setlist.named(\"Two Note\")\n    .drive(depot).endWhen(atSpeed);", "java", ctx(auto([])));
    if (!parsed.ok) throw new QuantityError(parsed.message);
    expect(parsed.doc.root.children[0]).toMatchObject({ commands: [{ phase: "endWhen", until: "atSpeed" }] });
  });

  it.each(LANGS)("keeps a typed Java method name, and the stored sensor of two with one code name, through a %s read", (lang) => {
    const sensors = buildSensorLookup([
      { id: "a", label: "A", codeRefs: { java: "beamBroken", python: "beam_broken", cpp: "beamBroken" } },
      { id: "b", label: "B", codeRefs: { java: "beamBroken", python: "beam_broken", cpp: "beamBroken" } },
    ]);
    const document = auto([
      { kind: "composer", id: "d", composerId: "depot", commands: [
        { id: "e", phase: "endWhen", until: "hasPiece()" },
        { id: "t", leg: "d1", phase: "at", at: { kind: "sensor", sensorId: "b" }, commandId: "cmd-aim" },
      ] },
      { kind: "check", id: "k", condition: { kind: "sensor", sensorId: "b" }, yes: { kind: "command", id: "y", commandId: "cmd-aim" }, no: null },
    ]);
    const result = generateRoutineSource(document, lang, { ...LOOKUP, sensors });
    if (!result.ok) throw new Error(JSON.stringify(result.issues));
    const parsed = parseAutoCode(authoredRegion(result.value.regions).text, lang, { ...ctx(document), sensors });
    if (!parsed.ok) throw new QuantityError(parsed.message);
    expect(parsed.doc.root).toEqual(document.root);
  });

  it("refuses code that would make an auto Tempo cannot load again, and leaves it editable", () => {
    const many = Array.from({ length: 65 }, () => ".run(0, 1, aimCommand)").join("");
    const tooMany = parseAutoCode(`Setlist twoNote = Setlist.named("Two Note")\n    .drive(depot)${many};`, "java", ctx(auto([])));
    expect(tooMany).toMatchObject({ ok: false, message: "A drive can carry 64 commands of its own. Move some to another drive of the path." });
    const long = `a${"b".repeat(128)}`;
    const tooLong = parseAutoCode(`Setlist twoNote = Setlist.named("Two Note")\n    .drive(depot).endWhen(${long});`, "java", ctx(auto([])));
    expect(tooLong).toMatchObject({ ok: false });
    if (!tooLong.ok) {
      expect(tooLong.unsupported).toBeUndefined();
      expect(tooLong.message).toMatch(/^An end-when name can be 128 characters long/);
    }
  });

  it("gives a path's waypoints ids when a .at(n) names one that has none, and hands them back", () => {
    const bare: PathProject = { ...DEPOT, id: "bare", name: "Bare", waypoints: DEPOT.waypoints.map(({ id: _id, ...rest }) => rest) };
    const parsed = parseAutoCode("Setlist twoNote = Setlist.named(\"Two Note\")\n    .drive(bare).at(2).run(0, 1, aimCommand);", "java",
      { ...ctx(auto([])), paths: { ...PATHS, bare } });
    if (!parsed.ok) throw new QuantityError(parsed.message);
    const minted = parsed.pathWaypoints?.bare;
    expect(minted?.every((waypoint) => typeof waypoint.id === "string")).toBe(true);
    expect(parsed.doc.root.children[0]).toMatchObject({ commands: [{ leg: minted![2].id }] });
  });
});

// the call-time refusals of the Setlist bindings, and code that breaks each.
const FIXTURE = resolve(repoRoot, "tests/fixtures/api/setlistMessages.json");
const messages = JSON.parse(readFileSync(FIXTURE, "utf8"));
const said = (message: string) => message.replace(/^\[Tempo\] /, "").toLowerCase();

describe("code the Setlist bindings refuse", () => {
  const drive = "Setlist twoNote = Setlist.named(\"Two Note\")\n    .drive(depot)";
  const refuse = (text: string, lang: CodeLang = "java") => {
    const parsed = parseAutoCode(text, lang, ctx(auto([])));
    if (parsed.ok) throw new Error("the code was read");
    expect(parsed.unsupported).toBeUndefined();
    return formatQuantityText(parsed.message, SI_UNITS).replace(/\.$/, "").toLowerCase();
  };
  const cases: [string, string, () => string][] = [
    ["noDrive", `Setlist twoNote = Setlist.named("Two Note")\n    .then(aimCommand).run(0, 1, shootCommand);`, () => messages.callTime.noDrive.message],
    ["atFromOne", `${drive}.at(0).run(0, 1, aimCommand);`, () => messages.callTime.atFromOne.message],
    ["always", `${drive}.at(1).run(Condition.always(), aimCommand);`, () => messages.callTime.always.message],
    ["otherwiseAfterWhen", `Setlist twoNote = Setlist.named("Two Note")\n    .then(aimCommand).otherwise(shootCommand);`, () => messages.callTime.otherwiseAfterWhen.message],
    ["giveUp", `${drive}.giveUpAfter(Seconds.of(0));`, () => messages.callTime.giveUp.message],
    ["waitDuration", `Setlist twoNote = Setlist.named("Two Note")\n    .wait(Seconds.of(-1));`, () => messages.callTime.waitDuration.message],
    ...["remaining", "passed", "entered", "exited"].map((kind): [string, string, () => string] =>
      [`legOnlyCondition ${kind}`, `${drive}.run(Condition.${kind}(1), aimCommand);`, () => messages.callTime.legOnlyCondition[kind].message]),
    ...["progress", "remaining", "passed", "entered", "exited", "inside", "always"].map((kind): [string, string, () => string] =>
      [`whenCondition ${kind}`, `Setlist twoNote = Setlist.named("Two Note")\n    .when(Condition.${kind}(1), depot);`, () => messages.callTime.whenCondition[kind].message]),
  ];
  it.each(cases)("refuses %s in the bindings' words", (_name, text, message) => {
    expect(refuse(text)).toContain(said(message()));
  });

  it("refuses a waypoint the path does not have, naming the path and its waypoints", () => {
    const shape = /^\[Tempo\] \.at\((\d+)\) is not a waypoint of .+, which has (\d+) waypoints?$/;
    for (const entry of messages.freeze.atOutOfRange) expect(entry.message).toMatch(shape);
    expect(refuse(`${drive}.at(3).run(0, 1, aimCommand);`)).toBe(".at(3) is not a waypoint of depot, which has 2 waypoints");
  });

  // each spelling the bindings renamed, as the editor reads it in each language.
  const renamed: [CodeLang, string, string][] = [
    ["java", `${drive}.leg(1).run(0, 1, aimCommand);`, "`.leg(` was renamed to `.at(`; write `.at(2)`"],
    ["python", "two_note = (Setlist.named(\"Two Note\")\n    .drive(depot).leg(1).run(0, 1, aim_command))", "`.leg(` was renamed to `.at(`; write `.at(2)`"],
    ["cpp", "auto twoNote = tempo::Setlist::named(\"Two Note\");\ntwoNote.drive(depot).leg(1).run(0, 1, Aim);", "`.leg(` was renamed to `.at(`; write `.at(2)`"],
    ["java", "Setlist twoNote = Setlist.named(\"Two Note\")\n    .leg(1);", "`.leg(` was renamed to `.at(`; write `.at(2)`"],
    ["java", "Setlist twoNote = Setlist.named(\"Two Note\")\n    .waitSeconds(0.5);", "`.waitseconds(` was renamed to `.wait(`; write `.wait(seconds.of(0.5))`"],
    ["python", "two_note = (Setlist.named(\"Two Note\")\n    .wait_seconds(0.5))", "`.wait_seconds(` was renamed to `.wait(`; write `.wait(0.5)`"],
    ["cpp", "auto twoNote = tempo::Setlist::named(\"Two Note\");\ntwoNote.wait_seconds(0.5);", "`.wait_seconds(` was renamed to `.wait(`; write `.wait(units::second_t{0.5})`"],
    ["java", "Setlist twoNote = Setlist.named(\"Two Note\")\n    .run(aimCommand);", "`.run(` was renamed to `.then(`; write `.then(...)`"],
    ["java", `${drive}\n    .run(aimCommand);`, "`.run(` was renamed to `.then(`; write `.then(...)`"],
    ["python", "two_note = (Setlist.named(\"Two Note\")\n    .run(aim_command))", "`.run(` was renamed to `.then(`; write `.then(...)`"],
    ["cpp", "auto twoNote = tempo::Setlist::named(\"Two Note\");\nauto aim = makeAimCommand();\ntwoNote.run(std::move(aim));", "`.run(` was renamed to `.then(`; write `.then(...)`"],
  ];
  it.each(renamed)("names the new spelling for a renamed call in %s", (lang, text, message) => {
    expect(refuse(text, lang)).toBe(message);
  });

  it.each(LANGS)("keeps %s code editable when a call is one the editor does not write", (lang) => {
    const text = authored(ALL, lang).replace(lang === "java" ? ".runAfter(shootCommand)" : lang === "python" ? ".run_after(shoot_command)" : ".run_after(Shoot)",
      lang === "java" ? ".run(Condition.passed(\"reef\"), shootCommand)" : lang === "python" ? ".run(Condition.passed(\"reef\"), shoot_command)" : ".run(tempo::Condition::passed(\"reef\"), Shoot)");
    const parsed = parseAutoCode(text, lang, ctx(ALL));
    expect(parsed).toMatchObject({ ok: false });
    if (!parsed.ok) {
      expect(parsed.unsupported).toBeUndefined();
      expect(parsed.message).toMatch(/at a point on the way to a waypoint, a match time or a sensor/);
    }
  });

  it("reads a C++ handle by the command it stands for, and refuses a local that ends with the function", () => {
    const read = (body: string) => parseAutoCode(`auto twoNote = tempo::Setlist::named("Two Note");\n${body}`, "cpp", ctx(auto([])));
    const handle = read("twoNote.drive(depot).run(0, 1, Aim).run_after(Aim);");
    if (!handle.ok) throw new QuantityError(handle.message);
    expect(handle.doc.root.children[0]).toMatchObject({ commands: [{ phase: "during", commandId: "cmd-aim" }, { phase: "after", commandId: "cmd-aim" }] });
    const local = read("auto a = makeAimCommand();\ntwoNote.drive(depot).run(0, 1, a.get());");
    expect(local).toMatchObject({ ok: false, message: "`a` ends with the function that builds the auto, and the run uses its command after that. Pass the handle robot code owns, `Aim`." });
    expect(read("twoNote.drive(depot).run(0, 1, aimCommand);")).toMatchObject({ ok: false });
  });

  it("refuses a C++ run command passed as a moved command, since a run borrows it", () => {
    const text = "auto twoNote = tempo::Setlist::named(\"Two Note\");\nauto a = makeAimCommand();\ntwoNote.drive(depot).run(0, 1, std::move(a));";
    const parsed = parseAutoCode(text, "cpp", ctx(auto([])));
    expect(parsed).toMatchObject({ ok: false });
    if (!parsed.ok) expect(parsed.message).toMatch(/borrows its command/);
  });

  it("refuses a check on a name that is no sensor's", () => {
    expect(refuse("Setlist twoNote = Setlist.named(\"Two Note\")\n    .when(atSpeed, depot);")).toContain("atspeed isn't the code name of a sensor");
  });
});

// the step verbs: `.then(...)` runs a command or another auto, `.wait(...)` takes
// each binding's time, and `.at(n)` names waypoint n with the start not counted.
describe("Setlist steps .then, .wait and .at", () => {
  const document = auto([
    { kind: "composer", id: "d", composerId: "depot", commands: [{ id: "r", leg: "d2", phase: "before", commandId: "cmd-aim" }] },
    { kind: "wait", id: "w", seconds: 0.25 },
    { kind: "command", id: "c", commandId: "cmd-shoot" },
    { kind: "setlist", id: "s", setlistId: "back-out-auto" },
  ]);
  const source = (lang: CodeLang, year: "2026" | "2027") => {
    const result = generateRoutineSource(document, lang, LOOKUP, year);
    if (!result.ok) throw new Error(JSON.stringify(result.issues));
    return authoredRegion(result.value.regions).text;
  };
  const WAIT: Record<string, string> = {
    "java 2026": ".wait(Seconds.of(0.25))", "java 2027": ".wait(Seconds.of(0.25))",
    "python 2026": ".wait(0.25)", "python 2027": ".wait(0.25)",
    "cpp 2026": ".wait(units::second_t{0.25})", "cpp 2027": ".wait(wpi::units::second_t{0.25})",
  };

  for (const lang of LANGS) {
    for (const year of ["2026", "2027"] as const) {
      it(`writes and reads back .then, .wait and .at in ${lang} for WPILib ${year}`, () => {
        const text = source(lang, year);
        expect(text).toContain(WAIT[`${lang} ${year}`]);
        expect(text).toContain(".at(2)");
        expect(text).toMatch(/\.then\(/);
        expect(text).not.toMatch(/\.run\(|waitSeconds|wait_seconds|\.leg\(/);
        const parsed = parseAutoCode(text, lang, ctx(document));
        if (!parsed.ok) throw new QuantityError(parsed.message);
        expect(parsed.doc.root).toEqual(document.root);
      });
    }
  }

  it.each([
    ["java", "Seconds.of(0.25)"], ["java", "Milliseconds.of(250)"], ["java", "0.25"], ["python", "0.25"],
    ["cpp", "units::second_t{0.25}"], ["cpp", "wpi::units::second_t{0.25}"], ["cpp", "units::millisecond_t{250}"],
  ] as const)("reads a %s wait of %s as a quarter second", (lang, time) => {
    const text = source(lang, "2026").replace(WAIT[`${lang} 2026`], `.wait(${time})`);
    const parsed = parseAutoCode(text, lang, ctx(document));
    if (!parsed.ok) throw new QuantityError(parsed.message);
    expect(parsed.doc.root.children[1]).toMatchObject({ kind: "wait", seconds: 0.25 });
  });

  const OLD_WAIT: Record<CodeLang, [string, string]> = {
    java: [".waitSeconds(0.25)", "`.waitSeconds(` was renamed to `.wait(`; write `.wait(Seconds.of(0.5))`."],
    python: [".wait_seconds(0.25)", "`.wait_seconds(` was renamed to `.wait(`; write `.wait(0.5)`."],
    cpp: [".wait_seconds(0.25)", "`.wait_seconds(` was renamed to `.wait(`; write `.wait(units::second_t{0.5})`."],
  };
  it.each(LANGS)("names .wait for the old wait spelling in %s", (lang) => {
    const [old, message] = OLD_WAIT[lang];
    const parsed = parseAutoCode(source(lang, "2026").replace(WAIT[`${lang} 2026`], old), lang, ctx(document));
    expect(parsed).toMatchObject({ ok: false, message });
  });

  it("reads a Java wait of a whole number as seconds", () => {
    const text = source("java", "2026").replace(WAIT["java 2026"], ".wait(1)");
    const parsed = parseAutoCode(text, "java", ctx(document));
    if (!parsed.ok) throw new QuantityError(parsed.message);
    expect(parsed.doc.root.children[1]).toMatchObject({ kind: "wait", seconds: 1 });
  });

  it.each([
    ["cpp", "0.25", "2026", "`.wait(` takes a time, not a bare number; write `.wait(units::second_t{0.5})`."],
    ["cpp", "0.25", "2027", "`.wait(` takes a time, not a bare number; write `.wait(wpi::units::second_t{0.5})`."],
  ] as const)("refuses a bare-number wait in %s, %s, for WPILib %s", (lang, time, year, message) => {
    const text = source(lang, year).replace(WAIT[`${lang} ${year}`], `.wait(${time})`);
    expect(parseAutoCode(text, lang, { ...ctx(document), year })).toMatchObject({ ok: false, message });
  });

  it("names the 2027 C++ spelling when an old wait is read for WPILib 2027", () => {
    const text = source("cpp", "2027").replace(WAIT["cpp 2027"], ".wait_seconds(0.25)");
    expect(parseAutoCode(text, "cpp", { ...ctx(document), year: "2027" })).toMatchObject({ ok: false,
      message: "`.wait_seconds(` was renamed to `.wait(`; write `.wait(wpi::units::second_t{0.5})`." });
  });

  it.each(LANGS)("names .at for a .leg(n) in %s", (lang) => {
    const parsed = parseAutoCode(source(lang, "2026").replace(".at(2)", ".leg(2)"), lang, ctx(document));
    expect(parsed).toMatchObject({ ok: false, message: "`.leg(` was renamed to `.at(`; write `.at(2)`." });
  });

  it.each(LANGS)("refuses an .at(n) past the path's last waypoint in %s", (lang) => {
    const parsed = parseAutoCode(source(lang, "2026").replace(".at(2)", ".at(3)"), lang, ctx(document));
    expect(parsed).toMatchObject({ ok: false, message: ".at(3) is not a waypoint of Depot, which has 2 waypoints." });
  });
});
