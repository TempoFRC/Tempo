import { QuantityError } from "../../units/measurements";
import { describe, expect, it } from "vitest";
import { derivedCodeRefs, withDerivedCodeNames } from "./codeNames";
import { robotCodeStub } from "./robotStub";

describe("code names spelled from a name", () => {
  it("follows each language's convention, with a make factory for a C++ command", () => {
    expect(derivedCodeRefs("Spin up", "command")).toEqual({ java: "spinUp", python: "spin_up", cpp: "makeSpinUp" });
    expect(derivedCodeRefs("Has piece", "sensor")).toEqual({ java: "hasPiece", python: "has_piece", cpp: "hasPiece" });
  });

  it("reads spaces, underscores, dashes and camel case as the same words", () => {
    for (const name of ["spin up", "spin_up", "Spin-Up", "spinUp", "  Spin   up  "]) {
      expect(derivedCodeRefs(name, "command").java).toBe("spinUp");
    }
    expect(derivedCodeRefs("Shoot 2", "command")).toEqual({ java: "shoot2", python: "shoot_2", cpp: "makeShoot2" });
  });

  it("spells nothing it could not write: no letters, or a leading digit", () => {
    expect(derivedCodeRefs("", "command")).toEqual({ java: "", python: "", cpp: "" });
    expect(derivedCodeRefs("!!", "sensor")).toEqual({ java: "", python: "", cpp: "" });
    expect(derivedCodeRefs("2 piece", "command").java).toBe("");
  });

  it("numbers a reserved word: a keyword, Tempo's own names, a builtin or a macro", () => {
    const sensor = (label: string) => withDerivedCodeNames({ version: 1, commands: [],
      sensors: [{ id: "s", label, codeRefs: { java: "", python: "", cpp: "" } }] }).sensors[0].codeRefs;
    expect(sensor("class")).toEqual({ java: "class2", python: "class2", cpp: "class2" });
    expect(sensor("Tempo sensor").python).toBe("tempo_sensor2");
    expect(sensor("errno").cpp).toBe("errno2");
    expect(sensor("max").cpp).toBe("max2");
    expect(sensor("print").python).toBe("print2");
  });

  it("fills only blank code names, and keeps one an edit just emptied", () => {
    const command = (java: string) => ({ id: "c", label: "Intake", effect: { kind: "none" as const }, driveOwnership: "none" as const,
      codeRefs: { java, python: "", cpp: "" } });
    expect(withDerivedCodeNames({ version: 1, sensors: [], commands: [command("intakeCommand")] }).commands[0].codeRefs)
      .toEqual({ java: "intakeCommand", python: "intake", cpp: "makeIntake" });
    const before = { version: 1 as const, sensors: [], commands: [{ ...command(""), codeRefs: { java: "intake", python: "", cpp: "" } }] };
    expect(withDerivedCodeNames({ version: 1, sensors: [], commands: [command("")] }, before).commands[0].codeRefs)
      .toEqual({ java: "", python: "intake", cpp: "makeIntake" });
  });

  it("keeps a code name already set when the name changes, so robot code that uses it still compiles", () => {
    const before = { version: 1 as const, sensors: [], commands: [{ id: "c", label: "Intake", effect: { kind: "none" as const }, driveOwnership: "none" as const, codeRefs: { java: "intake", python: "intake", cpp: "makeIntake" } }] };
    const renamed = { ...before, commands: [{ ...before.commands[0], label: "Floor intake" }] };
    expect(withDerivedCodeNames(renamed, before).commands[0].codeRefs).toEqual({ java: "intake", python: "intake", cpp: "makeIntake" });
    const cleared = { ...before, commands: [{ ...before.commands[0], codeRefs: { java: "", python: "intake", cpp: "makeIntake" } }] };
    expect(withDerivedCodeNames(cleared, before).commands[0].codeRefs.java).toBe("");
    expect(withDerivedCodeNames(cleared).commands[0].codeRefs.java).toBe("intake");
  });
});

describe("the line to paste into robot code", () => {
  it("declares a command that compiles and does nothing yet, in each language", () => {
    expect(robotCodeStub("spinUp", "java", "command")).toBe("@TempoCommand Command spinUp = Commands.none();");
    expect(robotCodeStub("spinUp()", "java", "command")).toBe("@TempoCommand Command spinUp() { return Commands.none(); }");
    expect(robotCodeStub("spin_up", "python", "command")).toBe("spin_up = tempo_command(commands2.cmd.none())");
    expect(robotCodeStub("spin_up()", "python", "command")).toBe("@tempo_command\ndef spin_up():\n    return commands2.cmd.none()");
    expect(robotCodeStub("makeSpinUp", "cpp", "command")).toBe("TEMPO_COMMAND makeSpinUp() { return ::tempo::wpilib::cmd::None(); }");
  });

  it("declares a condition that is never true yet, in each language", () => {
    expect(robotCodeStub("hasPiece", "java", "sensor")).toBe("@TempoSensor BooleanSupplier hasPiece = () -> false;");
    expect(robotCodeStub("hasPiece()", "java", "sensor")).toBe("@TempoSensor boolean hasPiece() { return false; }");
    expect(robotCodeStub("has_piece", "python", "sensor")).toBe("has_piece = tempo_sensor(lambda: False)");
    expect(robotCodeStub("hasPiece", "cpp", "sensor")).toBe("TEMPO_SENSOR hasPiece = [] { return false; };");
  });

  it("offers nothing without a code name", () => {
    expect(robotCodeStub("  ", "java", "command")).toBe("");
  });
});

describe("spelled names stay unique", () => {
  const command = (id: string, label: string, codeRefs = { java: "", python: "", cpp: "" }) =>
    ({ id, label, effect: { kind: "none" as const }, driveOwnership: "none" as const, codeRefs });

  it("numbers a name another command or sensor already has, in each language, never renaming one set", () => {
    const filled = withDerivedCodeNames({ version: 1, commands: [command("a", "Spin up"), command("b", "Spin-up")],
      sensors: [{ id: "s", label: "spin up", codeRefs: { java: "", python: "", cpp: "" } }] });
    expect(filled.commands.map((entry) => entry.codeRefs)).toEqual([
      { java: "spinUp", python: "spin_up", cpp: "makeSpinUp" },
      { java: "spinUp2", python: "spin_up2", cpp: "makeSpinUp2" },
    ]);
    // in C++ the two commands' handles are spinUp and spinUp2, so the sensor takes spinUp3.
    expect(filled.sensors[0].codeRefs).toEqual({ java: "spinUp3", python: "spin_up3", cpp: "spinUp3" });
    const set = withDerivedCodeNames({ version: 1, sensors: [], commands: [command("a", "Intake", { java: "intake", python: "", cpp: "" }), command("b", "intake")] });
    expect(set.commands[0].codeRefs.java).toBe("intake");
    expect(set.commands[1].codeRefs.java).toBe("intake2");
  });

  it("keeps a stored field for a language this build does not write", () => {
    const sensor = { id: "s", label: "Ready", codeRefs: { java: "", python: "", cpp: "", kotlin: "isReady" } };
    expect(withDerivedCodeNames({ version: 1, commands: [], sensors: [sensor] }).sensors[0].codeRefs)
      .toEqual({ java: "ready", python: "ready", cpp: "ready", kotlin: "isReady" });
  });

  it("exports two commands whose names spell alike and reads each back as itself, in every language", async () => {
    const { generateRoutineSource } = await import("../../code/codegen");
    const { parseAutoCode } = await import("../../code/lowerSetlist");
    const { authoredRegion } = await import("../../code/emit");
    const { buildNamedCommandLookup } = await import("./commandLookup");
    const { buildSensorLookup } = await import("./sensorLookup");
    const filled = withDerivedCodeNames({ version: 1, sensors: [], commands: [command("a", "Spin up"), command("b", "Spin-up")] });
    const namedCommands = buildNamedCommandLookup(filled.commands), sensors = buildSensorLookup([]);
    const auto = { id: "auto", name: "Twice", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
      root: { kind: "group" as const, id: "root", type: "sequence" as const, children: [
        { kind: "command" as const, id: "one", commandId: "a" }, { kind: "command" as const, id: "two", commandId: "b" }] } };
    for (const lang of ["java", "python", "cpp"] as const) {
      const result = generateRoutineSource(auto, lang, { composer: () => undefined, setlist: () => undefined, namedCommands, sensors });
      if (!result.ok) throw new Error(JSON.stringify(result.issues));
      const parsed = parseAutoCode(authoredRegion(result.value.regions).text, lang, { current: auto, paths: {}, autos: {}, commands: namedCommands, sensors });
      if (!parsed.ok) throw new QuantityError(parsed.message);
      expect(parsed.doc.root).toEqual(auto.root);
    }
  });
});
