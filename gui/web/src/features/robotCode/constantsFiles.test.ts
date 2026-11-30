import { describe, expect, it } from "vitest";
import { catalogConstantsFile, mergeCatalogs, type ConstantsConnection } from "../robot/constantStore";
import { codeFiles, type CodeFilesInput } from "./codeFiles";
import { constantsStates, isConstantsFile } from "./constantsFiles";
import { fileOfRoute } from "./codeScreenStore";

const CONSTANTS = "frc/robot/Constants.java", TUNER = "frc/robot/generated/TunerConstants.java";
const SOURCES: Record<string, string> = {
  [CONSTANTS]: "package frc.robot;\npublic class Constants {\n  public static final double robotMassKg = 54;\n  public static final double trackWidthMeters = 0.6;\n}",
  [TUNER]: "package frc.robot.generated;\npublic class TunerConstants {\n  public static final double kDriveGearRatio = 6.75;\n}",
};
const connection: ConstantsConnection = { root: "/robot/src/main/java", paths: [CONSTANTS, TUNER], auto: true };
const catalog = mergeCatalogs([CONSTANTS, TUNER].map((path) => catalogConstantsFile(path, SOURCES[path])));
const bindings = { mass: { expression: "frc.robot.Constants.robotMassKg", value: 54 }, frameLength: { expression: "frc.robot.Constants.robotMassKg", value: 54 },
  gearing: { expression: "(frc.robot.generated.TunerConstants.kDriveGearRatio * 1)", value: 6.75 } };

const input = (constants: CodeFilesInput["constants"]): CodeFilesInput => ({
  desktop: true, root: connection.root, lang: "java", generated: [], pieces: [], generationError: null, previews: null, master: true, live: {}, status: {}, pending: {},
  statusText: () => "", readBack: {}, removed: null, forgettable: () => false, deploy: null, constants, bindings: null, paths: {}, autos: {},
});

describe("constants files on the Code screen", () => {
  it("lists one row per connected file, each with the bindings that read it", () => {
    const sources = [{ path: CONSTANTS, source: SOURCES[CONSTANTS] }, { path: TUNER, source: SOURCES[TUNER] }];
    const states = constantsStates(connection, sources, bindings, catalog, null);
    // two properties bound to one constant count it once.
    expect(states.map((state) => [state.path, state.names.length, state.bound, state.count])).toEqual([[CONSTANTS, 2, 1, 2], [TUNER, 1, 1, 1]]);
    const rows = codeFiles(input(states)).filter((file) => isConstantsFile(file.id));
    expect(rows.map((file) => [file.id, file.name, file.dir, file.what])).toEqual([
      ["constants", "Constants.java", "frc/robot/", "Feeds Robot · 1 of 2 constants bound"],
      [`constants:${TUNER}`, "TunerConstants.java", "frc/robot/generated/", "Feeds Robot · 1 of 1 constant bound"]]);
    expect(rows.every((file) => file.group === "reads" && file.location?.root === connection.root)).toBe(true);
    // read files have no Live update or backups of their own, are not pieces of generated code, and never count as waiting.
    expect(rows.every((file) => file.sync === undefined && file.piece === undefined && !file.copyOnly && file.changes === 0)).toBe(true);
    expect(fileOfRoute(`constants:${TUNER}`)).toBe(`constants:${TUNER}`);
  });

  it("shows a read error on the file it names, and other errors on the first file", () => {
    const sources = [{ path: CONSTANTS, source: SOURCES[CONSTANTS] }, { path: TUNER, source: null, error: "Source file not found" }];
    const named = constantsStates(connection, sources, bindings, catalog, "TunerConstants.java: Source file not found");
    expect(named.map((state) => state.error ?? null)).toEqual([null, "Source file not found"]);
    const other = constantsStates(connection, sources.slice(0, 1), bindings, catalog, "Constants unavailable for: mass.");
    expect(other.map((state) => state.error ?? null)).toEqual(["Constants unavailable for: mass.", null]);
    const rows = codeFiles(input(named)).filter((file) => isConstantsFile(file.id));
    expect(rows.map((file) => file.chip.text)).toEqual(["Read just now", "Can't read"]);
  });

  it("reads a C++ project's headers from src/main", () => {
    const cpp = constantsStates({ root: "/robot/src/main/cpp", paths: ["include/Constants.h"], auto: false }, [], undefined, null, null);
    expect(cpp[0]).toMatchObject({ root: "/robot/src/main", path: "include/Constants.h", bound: 0 });
  });
});
