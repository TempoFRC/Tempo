import { beforeEach, describe, expect, it } from "vitest";
import { autosCreation, creationsIn } from "./autosCreation";
import { codeFiles, type CodeFilesInput } from "./codeFiles";
import { workspaceRobotFiles } from "./workspaceFiles";
import type { RobotCodeSettings } from "./destinations";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import type { WorkspaceBindings } from "../bindings/bindingsModel";
import { useProjectStore, type AutoProject } from "../../workspace/projectStore";
import { DEPOT_RUN } from "../../code/testFixtures";
import type { Lang } from "../../planner/types";

const BINDINGS: WorkspaceBindings = { version: 1,
  commands: [
    { id: "intake", label: "Intake", codeRefs: { java: "intake", python: "intake", cpp: "MakeIntake" }, effect: { kind: "none" }, driveOwnership: "none" },
    { id: "spin", label: "Spin up", codeRefs: { java: "spinUp()", python: "spin_up", cpp: "MakeSpinUp" }, effect: { kind: "none" }, driveOwnership: "none" },
  ] as WorkspaceBindings["commands"],
  sensors: [],
};

const HOMES: RobotCodeSettings = {
  java: { homes: { autos: { path: "frc/robot/autos/TempoPaths.java", kind: "file", scope: "frc.robot.autos" } } },
  python: { homes: { autos: { path: "autos/tempo_paths.py", kind: "file" } } },
  cpp: { homes: { autos: { path: "TempoPaths.h", kind: "file" } } },
};

/** an auto that runs Intake, then Spin up, then drives Depot Run. */
const AUTO: AutoProject = { id: "two-piece", name: "Two Piece", createdAt: 0, updatedAt: 0,
  root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "command", id: "a", commandId: "intake" }, { kind: "command", id: "b", commandId: "spin" },
    { kind: "composer", id: "c", composerId: DEPOT_RUN.id }] } };

beforeEach(() => {
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useSettingsStore.getState().update({ robotCode: structuredClone(HOMES) });
  useBindingsStore.setState({ bindings: structuredClone(BINDINGS) });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [AUTO.id]: structuredClone(AUTO) } });
});

const generated = (lang: Lang) => {
  useSettingsStore.getState().update({ defaultLang: lang });
  return workspaceRobotFiles().files.find((file) => file.id === "autos");
};

describe("the line that creates a whole autos file's class", () => {
  it.each([
    ["java", "import frc.robot.autos.TempoPaths;\n\nTempoPaths paths = new TempoPaths(intake, this::spinUp);\n"],
    ["python", "from autos.tempo_paths import TempoPaths\n\nself.paths = TempoPaths(intake, spin_up)\n"],
    ["cpp", "#include \"TempoPaths.h\"\n\ndecltype(TempoPaths::create(MakeIntake, MakeSpinUp)) m_autos = TempoPaths::create(MakeIntake, MakeSpinUp);\n"],
  ] as const)("passes %s the commands the constructor takes", (lang, text) => {
    expect(autosCreation(generated(lang), lang)).toEqual({ className: "TempoPaths", parameters: expect.any(Array), text });
  });

  it("keeps a Java local from shadowing the fields passed to its constructor", () => {
    const bindings = structuredClone(BINDINGS);
    bindings.commands[0].codeRefs.java = "paths";
    bindings.commands[1].codeRefs.java = "paths2";
    useBindingsStore.setState({ bindings });
    const creation = autosCreation(generated("java"), "java")!;
    expect(creation.text).toContain("TempoPaths paths3 = new TempoPaths(paths, paths2);");
  });

  it("passes a Java sensor field as it is and the method of the same name by reference", () => {
    useBindingsStore.setState({ bindings: { ...structuredClone(BINDINGS), sensors: [
      { id: "field", label: "Ready field", codeRefs: { java: "ready", python: "ready", cpp: "Ready" } },
      { id: "method", label: "Ready method", codeRefs: { java: "ready()", python: "ready", cpp: "Ready" } }] } });
    useProjectStore.getState().updateAuto(AUTO.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "check", id: "c", condition: { kind: "sensor", sensorId: "field" }, yes: { kind: "command", id: "y", commandId: "intake" }, no: null },
      { kind: "check", id: "d", condition: { kind: "sensor", sensorId: "method" }, yes: { kind: "command", id: "z", commandId: "intake" }, no: null }] } as AutoProject["root"] });
    const creation = autosCreation(generated("java"), "java")!;
    expect(creation.parameters.join(", ")).toMatch(/BooleanSupplier ready\b.*BooleanSupplier readySupplier/);
    expect(creation.text).toContain("new TempoPaths(intake, ready, this::ready)");
  });

  it.each(["java", "python", "cpp"] as const)("follows the constructor when the autos use no command in %s", (lang) => {
    useProjectStore.getState().updateAuto(AUTO.id, { root: { ...AUTO.root, children: [AUTO.root.children[2]] } });
    const creation = autosCreation(generated(lang), lang)!;
    expect(creation.parameters).toEqual([]);
    expect(creation.text).toMatch(lang === "cpp" ? /TempoPaths::create\(\)\) m_autos = TempoPaths::create\(\);/ : /TempoPaths\(\);?\n$/);
  });

  it.each(["2026", "2027"] as const)("keeps the %s chooser named autos when creating a drive-only auto", (wpilibYear) => {
    useSettingsStore.getState().update({ wpilibYear });
    useProjectStore.getState().updateAuto(AUTO.id, { root: { ...AUTO.root, children: [AUTO.root.children[2]] } });
    for (const lang of ["java", "python"] as const) {
      const creation = autosCreation(generated(lang), lang)!;
      expect(creation.text).not.toMatch(/\bautos\s*=/);
      expect(creationsIn(creation.text, lang, creation.className)).toEqual([{ line: 3, arguments: 0 }]);
    }
  });

  it.each(["java", "python", "cpp"] as const)("is not needed for autos in a block of a team class in %s", (lang) => {
    useSettingsStore.getState().update({ robotCode: { ...HOMES, [lang]: { homes: { autos: { path: lang === "java" ? "frc/robot/RobotContainer.java"
      : lang === "python" ? "robotcontainer.py" : "RobotContainer.cpp", kind: "block" } } } } });
    expect(autosCreation(generated(lang), lang)).toBeNull();
  });

  it("is found in robot code with how many arguments it passes", () => {
    expect(creationsIn("class A {\n  A() {\n    TempoPaths autos =\n      new frc.robot.autos.TempoPaths(intake, () -> shoot(a, b));\n  }\n}\n", "java", "TempoPaths"))
      .toEqual([{ line: 4, arguments: 2 }]);
    expect(creationsIn("from autos.tempo_paths import TempoPaths\n\nclass RobotContainer:\n    def __init__(self):\n        self.autos = TempoPaths()\n", "python", "TempoPaths"))
      .toEqual([{ line: 5, arguments: 0 }]);
    expect(creationsIn("struct R {\n  decltype(TempoPaths::create(MakeIntake)) m_autos = TempoPaths::create(MakeIntake);\n};\n", "cpp", "TempoPaths"))
      .toEqual([{ line: 2, arguments: 1 }]);
    expect(creationsIn("// new TempoPaths(a)\nString s = \"new TempoPaths(a)\";\n", "java", "TempoPaths")).toEqual([]);
  });
});

describe("the Create the autos row", () => {
  const input = (created?: CodeFilesInput["created"]): CodeFilesInput => {
    const file = generated("java")!;
    return { desktop: true, root: "/robot/src/main/java", lang: "java", generated: [file], pieces: [], generationError: null, previews: null,
      master: true, live: {}, status: {}, pending: {}, statusText: () => "", readBack: {}, removed: null, forgettable: () => false,
      deploy: null, constants: [], bindings: null, paths: {}, autos: {}, creation: autosCreation(file, "java"), created };
  };
  const row = (created?: CodeFilesInput["created"]) => codeFiles(input(created)).find((file) => file.id === "create")!;

  it("shows the line to copy while the project is not read", () => {
    expect(row()).toMatchObject({ name: "Create the autos", copyOnly: true, needs: false, after: expect.stringContaining("new TempoPaths(intake, this::spinUp)") });
  });

  it("needs the team until the project creates the class", () => {
    expect(row([])).toMatchObject({ needs: true, what: "not found", chip: { text: "Needs you" }, card: { title: "Your code doesn't create TempoPaths yet" } });
  });

  it("needs the team while the project passes another number of arguments", () => {
    expect(row([{ path: "frc/robot/RobotContainer.java", file: "RobotContainer.java", line: 40, arguments: 1 }])).toMatchObject({
      needs: true, what: "RobotContainer.java, line 40 · passes 1 argument, takes 2", card: { title: "TempoPaths takes 2 arguments now" } });
  });

  it("reads as done once the project creates it with the arguments it takes", () => {
    expect(row([{ path: "frc/robot/RobotContainer.java", file: "RobotContainer.java", line: 40, arguments: 2 }]))
      .toMatchObject({ needs: false, what: "RobotContainer.java, line 40", chip: { text: "In your code", tone: "success" }, card: null });
  });
});
