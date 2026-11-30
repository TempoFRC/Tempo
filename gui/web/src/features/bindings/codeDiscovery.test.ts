import { describe, expect, it } from "vitest";
import type { WorkspaceBindings } from "./bindingsModel";
import { markJavaUsability, mergeDiscovered, parseJavaManifest, scanCppSource, scanPythonSource, type DiscoveredBinding } from "./codeDiscovery";

const MANIFEST = JSON.stringify({
  schema: "tempo.bindings/v1", language: "java",
  commands: [{ name: "intake", owner: "frc.robot.Autos" }, { name: "backOff", owner: "frc.robot.Autos.Recovery" }],
  sensors: [{ name: "hasPiece", owner: "frc.robot.Autos" }],
});

describe("parseJavaManifest", () => {
  it("reads the processor's list", () => {
    expect(parseJavaManifest(MANIFEST)).toEqual([
      { kind: "command", name: "intake", where: "frc.robot.Autos" },
      { kind: "command", name: "backOff", where: "frc.robot.Autos.Recovery" },
      { kind: "sensor", name: "hasPiece", where: "frc.robot.Autos" },
    ]);
  });

  it("refuses a file that is not the processor's list", () => {
    expect(() => parseJavaManifest("{")).toThrow(/not valid JSON/);
    expect(() => parseJavaManifest(JSON.stringify({ schema: "other", language: "java", commands: [], sensors: [] }))).toThrow(/not a tempo.bindings\/v1/);
    expect(() => parseJavaManifest(JSON.stringify({ schema: "tempo.bindings/v1", language: "java", commands: [{ name: "a b", owner: "x" }], sensors: [] })))
      .toThrow(/malformed command/);
    // a missing list is named by its key, as the file names it.
    expect(() => parseJavaManifest(JSON.stringify({ schema: "tempo.bindings/v1", language: "java", commands: [] })))
      .toThrow('has no "sensors" list.');
    // a list's keys besides its commands and sensors are not read.
    expect(parseJavaManifest(JSON.stringify({ schema: "tempo.bindings/v1", language: "java", commands: [], sensors: [], other: {} }))).toEqual([]);
  });

  it("marks a field of another class as unusable from the autos class", () => {
    const marked = markJavaUsability(parseJavaManifest(MANIFEST), "frc/robot/Autos.java");
    expect(marked.map((entry) => [entry.name, entry.unusable ?? null])).toEqual([
      ["intake", null],
      ["backOff", "it is a member of frc.robot.Autos.Recovery, not of the autos class frc.robot.Autos"],
      ["hasPiece", null],
    ]);
    expect(markJavaUsability(parseJavaManifest(MANIFEST), "").every((entry) => !entry.unusable)).toBe(true);
    // an autos path given from the project root names the same class.
    expect(markJavaUsability(parseJavaManifest(MANIFEST), "src/main/java/frc/robot/Autos.java")[0].unusable).toBeUndefined();
  });
});

describe("scanPythonSource", () => {
  it("finds module-level markers and flags ones a class or function holds", () => {
    const source = [
      '"""autos. intake = tempo_command(nothing) is only prose here."""',
      "from tempo import tempo_command, tempo_sensor",
      "import tempo",
      "",
      "intake = tempo_command(superstructure.intake())",
      "score: commands2.Command = tempo.tempo_command(shooter.score())",
      "# comment = tempo_command(ignored)",
      "at_speed = tempo_sensor(lambda: shooter.at_speed())",
      "",
      "@tempo_sensor",
      "def has_piece() -> bool:",
      "    return True",
      "",
      "class Autos:",
      "    def __init__(self):",
      "        self.eject = tempo_command(intake.eject())",
      "",
      "    @tempo_sensor",
      "    @staticmethod",
      "    def ready() -> bool:",
      "        return True",
    ].join("\n");
    const found = scanPythonSource(source, "autos.py");
    expect(found.map((entry) => [entry.kind, entry.name, !!entry.unusable])).toEqual([
      ["command", "intake", false],
      ["command", "score", false],
      ["sensor", "at_speed", false],
      ["sensor", "has_piece", false],
      ["command", "eject", true],
      ["sensor", "ready", true],
    ]);
  });

  it("reads Windows line endings, a comment under a decorator, and a top-level if", () => {
    const source = [
      "@tempo_sensor",
      "# polled every loop",
      "def has_piece() -> bool:",
      "    return True",
      "",
      "if RobotBase.isSimulation():",
      "    intake = tempo_command(sim_intake())",
      "else:",
      "    try:",
      "        intake = tempo_command(real_intake())",
      "    except ImportError:",
      "        pass",
      "",
      "def make():",
      "    if True:",
      "        local = tempo_command(x())",
    ].join("\r\n");
    expect(scanPythonSource(source, "autos.py").map((entry) => [entry.name, !!entry.unusable])).toEqual([
      ["has_piece", false],
      ["intake", false],
      ["intake", false],
      ["local", true],
    ]);
  });

  it("follows import aliases for the markers and the module", () => {
    const source = [
      "from tempo import (Composer, tempo_command as tc,",
      "                   tempo_sensor as ts)",
      "import tempo.bindings as tb",
      "intake = tc(superstructure.intake_command())",
      "eject = (",
      "    tc(superstructure.intake_command())",
      ")",
      "score = tb.tempo_command(shooter.score())",
      "@ts",
      "def ready() -> bool:",
      "    return True",
    ].join("\n");
    expect(scanPythonSource(source, "autos.py").map((entry) => [entry.kind, entry.name])).toEqual([
      ["command", "intake"],
      ["command", "eject"],
      ["command", "score"],
      ["sensor", "ready"],
    ]);
  });
});

describe("marked methods", () => {
  it("reads the Java list's calls and Python's decorated command functions", () => {
    const java = parseJavaManifest(JSON.stringify({
      schema: "tempo.bindings/v1", language: "java",
      commands: [{ name: "score", owner: "frc.robot.Autos", call: true }],
      sensors: [{ name: "hasPiece", owner: "frc.robot.Autos", call: true }],
    }));
    expect(java).toEqual([
      { kind: "command", name: "score", where: "frc.robot.Autos", call: true },
      { kind: "sensor", name: "hasPiece", where: "frc.robot.Autos", call: true },
    ]);
    const python = scanPythonSource([
      "@tempo_command",
      "def score():",
      "    return shooter.score()",
      "",
      "@tempo_sensor",
      "def ready() -> bool:",
      "    return True",
    ].join("\n"), "autos.py");
    expect(python).toEqual([
      { kind: "command", name: "score", where: "autos.py", line: 1, call: true },
      { kind: "sensor", name: "ready", where: "autos.py", line: 5 },
    ]);
    expect(scanPythonSource("@tempo_command\nasync def eject():\n    return None\n", "autos.py")).toEqual([
      { kind: "command", name: "eject", where: "autos.py", line: 1, call: true,
        unusable: "it is an async def, which returns a coroutine the autos cannot run" },
    ]);
  });

  it("stores a method's code name as its call and labels it with the name", () => {
    const { bindings, report } = mergeDiscovered({ version: 1, commands: [], sensors: [] }, [
      { kind: "command", name: "score", where: "frc.robot.Autos", call: true },
      { kind: "sensor", name: "hasPiece", where: "frc.robot.Autos", call: true },
    ], "java", (kind) => `${kind}-1`);
    expect(bindings.commands.map((command) => [command.label, command.codeRefs.java])).toEqual([["score", "score()"]]);
    expect(bindings.sensors.map((sensor) => [sensor.label, sensor.codeRefs.java])).toEqual([["hasPiece", "hasPiece()"]]);
    expect(report.missing).toEqual([]);
  });
});

describe("scanCppSource", () => {
  it("names the declarator each marker types, factories for commands and variables for sensors", () => {
    const source = [
      '#include "tempo/wpi/Bindings.h"',
      "#define TEMPO_COMMAND ::frc2::CommandPtr",
      "// TEMPO_COMMAND Commented();",
      'const char* text = "TEMPO_SENSOR inAString;";',
      "TEMPO_COMMAND Intake();",
      "TEMPO_COMMAND RobotContainer::Score() {",
      "  return frc2::cmd::None();",
      "}",
      "struct Autos {",
      "  TEMPO_SENSOR hasPiece = [this] { return pieces > 0; };",
      "  TEMPO_SENSOR atSpeed{[] { return true; }};",
      "  TEMPO_SENSOR ready([] { return true; });",
      "  TEMPO_COMMAND held = Intake();",
      "  TEMPO_SENSOR Beam();",
      "};",
    ].join("\r\n");
    expect(scanCppSource(source, "Autos.cpp").map((entry) => [entry.kind, entry.name, entry.unusable ?? null])).toEqual([
      ["command", "Intake", null],
      ["command", "Score", null],
      ["sensor", "hasPiece", null],
      ["sensor", "atSpeed", null],
      ["sensor", "ready", null],
      ["command", "held", "TEMPO_COMMAND marks a factory function the generated autos call; this declares a variable"],
      ["sensor", "Beam", "TEMPO_SENSOR marks a predicate variable the generated autos pass on; this declares a function"],
    ]);
  });
});

describe("mergeDiscovered", () => {
  const ids = () => {
    let n = 0;
    return (kind: string) => `${kind}-${++n}`;
  };
  const registry = (): WorkspaceBindings => ({
    version: 1,
    commands: [
      { id: "c-known", label: "intake", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "intake", python: "", cpp: "" } },
      { id: "c-label", label: "score", effect: { kind: "none" }, driveOwnership: "unknown", codeRefs: { java: "", python: "score", cpp: "" } },
      { id: "c-taken", label: "eject", effect: { kind: "none" }, driveOwnership: "unknown", codeRefs: { java: "ejectCommand", python: "", cpp: "" } },
      { id: "c-gone", label: "Old", effect: { kind: "none" }, driveOwnership: "unknown", codeRefs: { java: "oldCommand", python: "", cpp: "" } },
    ],
    sensors: [],
  });
  const found: DiscoveredBinding[] = [
    { kind: "command", name: "intake", where: "frc.robot.Autos" },
    { kind: "command", name: "score", where: "frc.robot.Autos" },
    { kind: "command", name: "eject", where: "frc.robot.Autos" },
    { kind: "command", name: "climb", where: "frc.robot.Autos" },
    { kind: "command", name: "climb", where: "frc.robot.Autos" },
    { kind: "command", name: "hidden", where: "frc.robot.Other", unusable: "elsewhere" },
    { kind: "sensor", name: "hasPiece", where: "frc.robot.Autos" },
  ];

  it("adds new names, fills an empty code name by label, and never overwrites or deletes", () => {
    const { bindings, report } = mergeDiscovered(registry(), found, "java", ids());
    expect(report.added).toEqual([{ kind: "command", name: "climb" }, { kind: "sensor", name: "hasPiece" }]);
    expect(report.matched).toEqual([{ kind: "command", name: "intake" }, { kind: "command", name: "score" }]);
    expect(report.skipped).toEqual([
      { kind: "command", name: "eject", where: "frc.robot.Autos", reason: "the command labelled eject already names ejectCommand in java" },
      { kind: "command", name: "hidden", where: "frc.robot.Other", reason: "elsewhere" },
    ]);
    expect(report.missing).toEqual([
      { kind: "command", label: "eject", name: "ejectCommand" },
      { kind: "command", label: "Old", name: "oldCommand" },
    ]);

    expect(bindings.commands.map((command) => command.id)).toEqual(["c-known", "c-label", "c-taken", "c-gone", "command-1"]);
    expect(bindings.commands[1].codeRefs).toEqual({ java: "score", python: "score", cpp: "" });
    expect(bindings.commands[4]).toEqual({ id: "command-1", label: "climb", effect: { kind: "none" }, driveOwnership: "unknown",
      codeRefs: { java: "climb", python: "", cpp: "" } });
    expect(bindings.sensors).toEqual([{ id: "sensor-2", label: "hasPiece", codeRefs: { java: "hasPiece", python: "", cpp: "" } }]);
  });

  it("changes nothing the second time", () => {
    const first = mergeDiscovered(registry(), found, "java", ids());
    const second = mergeDiscovered(first.bindings, found, "java", ids());
    expect(second.bindings).toEqual(first.bindings);
    expect(second.report.added).toEqual([]);
  });
});

it("imports one usable reference for every ordering of duplicate declarations", () => {
  const good: DiscoveredBinding = { kind: "command", name: "intake", where: "Autos.cpp" };
  const duplicate: DiscoveredBinding = { ...good, where: "Autos.h" };
  const inaccessible: DiscoveredBinding = { ...good, where: "Other.cpp", unusable: "outside the autos class" };
  for (const first of [good, duplicate, inaccessible]) {
    for (const second of [good, duplicate, inaccessible].filter((entry) => entry !== first)) {
      const third = [good, duplicate, inaccessible].find((entry) => entry !== first && entry !== second)!;
      const merged = mergeDiscovered({ version: 1, commands: [], sensors: [] }, [first, second, third], "cpp", () => "intake");
      expect(merged.bindings.commands).toHaveLength(1);
      expect(merged.bindings.commands[0].codeRefs.cpp).toBe("intake");
      expect(merged.report.skipped).toEqual([]);
    }
  }
});

it("records marker lines across source folders, line endings and masked text", () => {
  for (const ending of ["\n", "\r\n", "\r"]) for (const folder of ["", "subsystems/", "commands/nested/"]) {
    const py = ["# hidden = tempo_command(x)", 'text = "@tempo_sensor"', "intake = tempo_command(x)", "@tempo_sensor", "def ready():", "    return True"].join(ending);
    expect(scanPythonSource(py, `${folder}arbitrary.py`).map(({ name, where, line }) => ({ name, where, line }))).toEqual([
      { name: "intake", where: `${folder}arbitrary.py`, line: 3 }, { name: "ready", where: `${folder}arbitrary.py`, line: 4 },
    ]);
    const cpp = ['// TEMPO_COMMAND Hidden();', 'const char* text = "TEMPO_SENSOR hidden;";', 'TEMPO_COMMAND Intake();', 'TEMPO_SENSOR ready;'].join(ending);
    expect(scanCppSource(cpp, `${folder}Arbitrary.h`).map(({ name, where, line }) => ({ name, where, line }))).toEqual([
      { name: "Intake", where: `${folder}Arbitrary.h`, line: 3 }, { name: "ready", where: `${folder}Arbitrary.h`, line: 4 },
    ]);
  }
});
