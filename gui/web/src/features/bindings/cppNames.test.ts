// the C++ handle each command is passed by: a label kept as typed, converted to
// lowerCamelCase, or a factory's name with Handle, numbered in creation order.
import { describe, expect, it } from "vitest";
import { cppCommandHandles, cppNameFromLabel, isCppName, type CppNamedCommand } from "./cppNames";
import { buildCommandCallMap, commandCallFor } from "./extensionResolve";
import { SOURCE_KEYWORDS } from "../../code/codeName";
import { CPP_MACRO_NAMES } from "./cppMacros";

const command = (id: string, label: string, cpp = "", name?: string) => ({
  id, label, ...(name ? { name } : {}), codeRefs: { java: "", python: "", cpp },
});
const handles = (...commands: CppNamedCommand[]) => Object.fromEntries(cppCommandHandles(commands));

describe("a command's C++ handle", () => {
  it.each([
    ["Intake", "Intake"],
    ["intake_roller", "intake_roller"],
    ["IntakeNote", "IntakeNote"],
    ["_intake", "_intake"],
    ["Spin up", "spinUp"],
    ["Deploy intake", "deployIntake"],
    ["  Spin   up  ", "spinUp"],
    ["spin-up!", "spinUp"],
    ["Aim at AMP", "aimAtAmp"],
    ["Score (L4)", "scoreL4"],
    ["Shoot 2 pieces", "shoot2Pieces"],
    ["2 piece", "piece2"],
    ["3 note auto", "noteAuto3"],
    ["2nd shot", "shot2nd"],
    ["Élévateur haut", "elevateurHaut"],
    ["Café", "cafe"],
    ["日本 intake", "intake"],
    ["delete", "delete2"],
    ["class", "class2"],
    ["New!", "new2"],
    ["__intake", "intake"],
    ["_Intake", "intake"],
    // compatibility forms fold to plain letters; a letter with none separates words.
    ["ﬁre", "fire"],
    ["Ｓｐｉｎ ｕｐ", "spinUp"],
    ["Straße", "straE"],
    ["Kırmızı", "kRmZ"],
    // macros the preprocessor would replace take a number, like keywords.
    ["NULL", "NULL2"],
    ["EOF", "EOF2"],
    ["errno", "errno2"],
    ["Stdin!", "stdin2"],
    ["stdout", "stdout2"],
    ["stderr", "stderr2"],
    ["assert", "assert2"],
    ["offsetof", "offsetof2"],
    ["linux", "linux2"],
    ["Unix", "Unix"],
    ["unix", "unix2"],
    ["INFINITY", "INFINITY2"],
    ["SIGINT", "SIGINT2"],
    ["PRId64", "PRId642"],
  ])("names a command labeled %j %s", (label, expected) => {
    expect(handles(command("c", label, "makeC")).c).toBe(expected);
  });

  it("keeps every handle off every sensor's C++ name, and numbers past it", () => {
    const sensors = ["spinUp", "Intake", "makeJapanHandle"];
    expect(Object.fromEntries(cppCommandHandles([command("a", "Spin up", "makeSpinUp"), command("b", "Intake", "makeIntake"),
      command("c", "日本", "makeJapan")], sensors))).toEqual({ a: "spinUp2", b: "Intake2", c: "makeJapanHandle2" });
    // a sensor's name counts as taken before every command, so the order of the commands decides the rest.
    expect(Object.fromEntries(cppCommandHandles([command("a", "Spin up", "makeA"), command("b", "spinUp2", "makeB")], ["spinUp"])))
      .toEqual({ a: "spinUp2", b: "spinUp22" });
  });

  it("falls back to the factory's name with Handle only for a label with no letter to start a name", () => {
    expect(handles(command("a", "日本", "makeJapan"), command("b", "123", "makeCount"), command("c", "", "makeBlank"), command("d", "!?", "makeMark")))
      .toEqual({ a: "makeJapanHandle", b: "makeCountHandle", c: "makeBlankHandle", d: "makeMarkHandle" });
    expect(handles(command("a", "日本"))).toEqual({});
  });

  it("names a command by the stored name path events call it by, when it has one", () => {
    expect(handles(command("a", "Roller", "makeRoller", "intake"), command("b", "Arm", "makeArm", "deploy arm")))
      .toEqual({ a: "intake", b: "deployArm" });
  });

  it("numbers a name an earlier command holds as its handle or factory, or the command's own factory", () => {
    expect(handles(command("a", "Spin up", "makeSpinUp"), command("b", "spin-up", "makeSpinUpFast"), command("c", "Spin up!", "makeSpinUpSlow")))
      .toEqual({ a: "spinUp", b: "spinUp2", c: "spinUp3" });
    expect(handles(command("a", "Intake", "makeA"), command("b", "Intake", "makeB"))).toEqual({ a: "Intake", b: "Intake2" });
    expect(handles(command("a", "Intake arm", "intake"), command("b", "intake", "makeIntake"))).toEqual({ a: "intakeArm", b: "intake2" });
    expect(handles(command("a", "stow", "stow"))).toEqual({ a: "stow2" });
    expect(handles(command("a", "Deploy intake", "makeIntake"), command("b", "Intake too", "makeIntake"), command("c", "日本", "makeIntake")))
      .toEqual({ a: "deployIntake", b: "intakeToo", c: "makeIntakeHandle" });
    expect(handles(command("a", "日本", "makeIntake"), command("b", "中文", "makeIntake"))).toEqual({ a: "makeIntakeHandle", b: "makeIntakeHandle2" });
  });

  it("renames no command when one is added, whatever its label or factory", () => {
    const first = [command("a", "Spin up", "makeSpinUp"), command("b", "Intake", "makeIntake"), command("c", "日本", "makeJapan")];
    const before = handles(...first);
    expect(before).toEqual({ a: "spinUp", b: "Intake", c: "makeJapanHandle" });
    const later = [command("d", "Spin up", "spinUp"), command("e", "spinUp", "Intake"), command("f", "makeJapanHandle", "x"), command("g", "Intake", "makeIntake")];
    for (const added of later) {
      const after = handles(...first, added);
      expect({ a: after.a, b: after.b, c: after.c }).toEqual(before);
    }
    expect(handles(...first, ...later)).toMatchObject({ d: "spinUp2", e: "spinUp3", f: "makeJapanHandle2", g: "Intake2" });
  });

  it("keeps the first of two commands with one id, as the command lookup does", () => {
    expect(handles(command("a", "Spin up", "makeSpinUp"), command("a", "Other", "makeOther"), command("b", "Spin up", "makeB")))
      .toEqual({ a: "spinUp", b: "spinUp2" });
  });

  it("gives every command a C++ name no other command or sensor holds, stable as commands are added", () => {
    // a seeded mix of labels, factories and sensor names that collide with each other in every way the rule covers.
    let seed = 7;
    const next = (n: number) => { seed = (seed * 1103515245 + 12345) % 2147483648; return seed % n; };
    const labels = ["Spin up", "spinUp", "spin-up", "Intake", "intake", "Intake2", "2 piece", "piece2", "class", "delete", "日本", "", "stow", "Élan",
      "makeIntakeHandle", "NULL", "errno", "Std out"];
    const factories = ["", "makeIntake", "intake", "spinUp", "stow", "Intake", "piece2", "makeSpinUp", "class2"];
    const sensorNames = ["", "spinUp2", "hasNote", "intake2", "piece2"];
    for (let round = 0; round < 200; round++) {
      const commands = Array.from({ length: 1 + next(8) }, (_, index) => command(`c${index}`, labels[next(labels.length)], factories[next(factories.length)]));
      const sensors = Array.from({ length: next(3) }, () => sensorNames[next(sensorNames.length)]).filter(Boolean);
      const all = cppCommandHandles(commands, sensors);
      const names = [...all.values()];
      expect(new Set(names).size).toBe(names.length);
      commands.forEach((entry, index) => {
        const name = all.get(entry.id);
        if (name == null) return;
        expect(isCppName(name) && !SOURCE_KEYWORDS.cpp.has(name) && !CPP_MACRO_NAMES.has(name)).toBe(true);
        expect(name).not.toBe(entry.codeRefs.cpp);
        expect(sensors).not.toContain(name);
        expect(commands.slice(0, index).map((earlier) => earlier.codeRefs.cpp)).not.toContain(name);
        expect(cppCommandHandles(commands.slice(0, index + 1), sensors).get(entry.id)).toBe(name);
      });
    }
  });
});

describe("a label's words as a C++ name", () => {
  it("has none without a word that starts with a letter", () => {
    expect([cppNameFromLabel("42"), cppNameFromLabel("日本"), cppNameFromLabel("  ")]).toEqual([null, null, null]);
  });

  it("is always a name C++ can declare, apart from a keyword or a macro", () => {
    for (const label of ["Spin up", "2 piece", "a__b", "_X y", "Élan vital", "x-1-2"]) {
      const name = cppNameFromLabel(label)!;
      expect(isCppName(name)).toBe(true);
    }
    expect([cppNameFromLabel("Delete!"), cppNameFromLabel("Std in")]).toEqual(["delete", "stdIn"]);
  });
});

describe("a path hook's C++ name", () => {
  it("is the handle of the first command with the hook's alias, or the alias itself where they agree", () => {
    const calls = buildCommandCallMap([command("a", "Spin up", "makeSpinUp"), command("b", "Spin up", "makeB"), command("c", "Intake", "makeIntake"),
      command("d", "stow", "stow")]);
    expect(commandCallFor(calls, "Spin up", "cpp")).toBe("spinUp");
    expect(commandCallFor(calls, " Spin up ", "cpp")).toBe("spinUp");
    expect(commandCallFor(calls, "Intake", "cpp")).toBeUndefined();
    expect(commandCallFor(calls, "stow", "cpp")).toBe("stow2");
    expect(commandCallFor(calls, "Unlinked", "cpp")).toBeUndefined();
    expect([commandCallFor(calls, "Spin up", "java"), commandCallFor(calls, "Spin up", "python")]).toEqual([undefined, undefined]);
  });

  it("writes the first command with the alias in every language", () => {
    const calls = buildCommandCallMap([
      { id: "a", label: "Spin up", codeRefs: { java: "spinUpCommand", python: "spin_up_command", cpp: "makeSpinUp" } },
      { id: "b", label: "Spin up", codeRefs: { java: "spinUp()", python: "spin_up()", cpp: "makeB" } },
    ]);
    expect([commandCallFor(calls, "Spin up", "java"), commandCallFor(calls, "Spin up", "python"), commandCallFor(calls, "Spin up", "cpp")])
      .toEqual(["spinUpCommand", "spin_up_command", "spinUp"]);
    const method = buildCommandCallMap([{ id: "b", label: "Spin up", codeRefs: { java: "spinUp()", python: "spin_up()", cpp: "makeB" } }]);
    expect([commandCallFor(method, "Spin up", "java"), commandCallFor(method, "Spin up", "python")]).toEqual(["spinUp()", "spin_up()"]);
  });
});

describe("the names robot code declares for commands and sensors", () => {
  it("lists what a generated variable in each language would redeclare or hide, and who owns each C++ name", () => {
    const calls = buildCommandCallMap([
      { id: "a", label: "Spin up", codeRefs: { java: "spinUpCommand", python: "spin_up_command", cpp: "makeSpinUp" } },
      { id: "b", label: "Intake", codeRefs: { java: "intake()", python: "intake()", cpp: "makeIntake" } },
      { id: "c", label: "日本", codeRefs: { java: "", python: "", cpp: "" } },
      { id: "d", label: "Legacy" },
    ], [
      { id: "s", label: "Has note", codeRefs: { java: "hasNote()", python: "has_note", cpp: "hasNote" } },
      { id: "t", label: "Hopper full", codeRefs: { java: "hopperFull", python: "hopper_full", cpp: "hopperFull" } },
    ]);
    expect(calls.names?.declared).toEqual({
      java: ["spinUpCommand", "hopperFull"],
      python: ["spin_up_command", "intake", "has_note", "hopper_full"],
      cpp: ["hasNote", "hopperFull", "spinUp", "makeSpinUp", "Intake", "makeIntake", "Legacy"],
    });
    expect([...calls.names!.aliases]).toEqual(["Spin up", "Intake", "日本", "Legacy"]);
    expect(Object.fromEntries(calls.names!.cpp)).toMatchObject({
      hasNote: { kind: "sensor", label: "Has note" }, spinUp: { kind: "handle", label: "Spin up" }, makeIntake: { kind: "factory", label: "Intake" },
    });
  });

  it("passes a hook's command by a handle that steps aside for a sensor", () => {
    const calls = buildCommandCallMap([{ id: "a", label: "Spin up", codeRefs: { java: "", python: "", cpp: "makeSpinUp" } }],
      [{ id: "s", label: "Spun up", codeRefs: { java: "spinUp", python: "spin_up", cpp: "spinUp" } }]);
    expect(commandCallFor(calls, "Spin up", "cpp")).toBe("spinUp2");
  });
});

describe("the C++ macro names", () => {
  it("hold the macros the standard headers define that a label can become", () => {
    for (const name of ["NULL", "EOF", "errno", "stdin", "stdout", "stderr", "assert", "offsetof", "linux", "unix", "NAN", "INFINITY",
      "EINVAL", "SIGTERM", "PRIu64", "SCNxPTR", "WEOF", "BUFSIZ"]) expect(CPP_MACRO_NAMES.has(name), name).toBe(true);
    // lowerCamelCase never writes an underscore, and none of the names has one.
    expect([...CPP_MACRO_NAMES].filter((name) => name.includes("_"))).toEqual([]);
    expect(CPP_MACRO_NAMES.size).toBe(439);
  });
});
