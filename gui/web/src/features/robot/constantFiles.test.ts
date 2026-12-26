import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { isTauri } from "../../platform/tauriBridge";
import { readCodeFile } from "../sync/sourceFiles";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "./robotStore";
import { bindRobotConstant } from "./constantBindings";
import {
  autoConnectConstants, catalogConstantsFile, connectRobotConstants, constantsBase, constantsBlocker, disconnectRobotConstants,
  findConstantsFiles, loadConnection, mergeCatalogs, readConnectedConstants, refreshRobotConstants, sourceConstantScope, sourceConstantValues, useConstantStore,
} from "./constantStore";

vi.mock("../sync/sourceFiles", () => ({ readCodeFile: vi.fn(), writeCodeFile: vi.fn() }));
vi.mock("../../platform/tauriBridge", () => ({ isTauri: vi.fn(), invoke: vi.fn(), readFile: vi.fn(), writeFile: vi.fn() }));
vi.mock("../../workspace/persist", () => ({ save: vi.fn(), loadPersisted: vi.fn() }));

const ROOT = "/robot/src/main/java";
const CONSTANTS = "frc/robot/Constants.java", TUNER = "frc/robot/generated/TunerConstants.java";
const SOURCES: Record<string, string> = {
  [CONSTANTS]: "package frc.robot;\npublic class Constants {\n  public static final double robotMassKg = 54;\n  public static final double trackWidthMeters = 0.6;\n}",
  [TUNER]: "package frc.robot.generated;\npublic class TunerConstants {\n  public static final double kDriveGearRatio = 6.75;\n  private static final double kSteerGearRatio = 21.4;\n}",
};
const lister = (paths: string[]) => ({ list: vi.fn(async () => paths) });

beforeEach(() => {
  vi.resetAllMocks();
  localStorage.clear();
  vi.mocked(isTauri).mockReturnValue(true);
  vi.mocked(readCodeFile).mockImplementation(async (_root, path) => {
    if (!(path in SOURCES)) throw new Error("Source file not found");
    return SOURCES[path];
  });
  useSettingsStore.setState({ codebaseDir: ROOT, defaultLang: "java" });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  disconnectRobotConstants();
  localStorage.clear();
  useConstantStore.setState({ connection: null, catalog: null, error: null, loading: false });
});
afterEach(() => vi.restoreAllMocks());

describe("a connection saved by an older build", () => {
  it("reads a single-file connection as that one file chosen by hand", () => {
    localStorage.setItem("tempo.constants.v1", JSON.stringify({ root: ROOT, path: CONSTANTS }));
    expect(loadConnection()).toEqual({ root: ROOT, paths: [CONSTANTS], auto: false });
  });

  it("keeps working: its bindings refresh, and the next save moves it to the new key", async () => {
    localStorage.setItem("tempo.constants.v1", JSON.stringify({ root: ROOT, path: CONSTANTS }));
    useConstantStore.setState({ connection: loadConnection() });
    useRobotStore.getState().setRobot((cfg) => bindRobotConstant(cfg, "mass", { expression: "frc.robot.Constants.robotMassKg", value: 54 }));
    SOURCES[CONSTANTS] = SOURCES[CONSTANTS].replace("= 54", "= 60");
    try {
      await refreshRobotConstants();
      expect(useRobotStore.getState().config.mass).toBe("60 kg");
      expect(constantsBlocker()).toBeNull();
      await connectRobotConstants({ root: ROOT, paths: [CONSTANTS, TUNER], auto: false });
      expect(localStorage.getItem("tempo.constants.v1")).toBeNull();
      expect(JSON.parse(localStorage.getItem("tempo.constants.v2")!)).toEqual({ root: ROOT, paths: [CONSTANTS, TUNER], auto: false });
    } finally { SOURCES[CONSTANTS] = SOURCES[CONSTANTS].replace("= 60", "= 54"); }
  });

  it("ignores a saved connection that is not a constants file", () => {
    localStorage.setItem("tempo.constants.v1", JSON.stringify({ root: ROOT, path: "Constants.py" }));
    expect(loadConnection()).toBeNull();
    localStorage.setItem("tempo.constants.v2", JSON.stringify({ root: ROOT, paths: ["../outside/Constants.java"], auto: true }));
    expect(loadConnection()).toBeNull();
  });
});

describe("several constants files", () => {
  it("merges the files' constants under short names with their class", async () => {
    await connectRobotConstants({ root: ROOT, paths: [CONSTANTS, TUNER], auto: false });
    const catalog = useConstantStore.getState().catalog!;
    expect(catalog.files.map((file) => file.path)).toEqual([CONSTANTS, TUNER]);
    expect(catalog.constants.map((entry) => [entry.name, entry.expression])).toEqual([
      ["Constants.robotMassKg", "frc.robot.Constants.robotMassKg"], ["Constants.trackWidthMeters", "frc.robot.Constants.trackWidthMeters"],
      ["TunerConstants.kDriveGearRatio", "frc.robot.generated.TunerConstants.kDriveGearRatio"]]);
    expect(catalog.privateConstants).toEqual([{ name: "TunerConstants.kSteerGearRatio", type: "double", value: 21.4 }]);
  });

  it("refreshes bindings from each file, and names the file that can't be read", async () => {
    await connectRobotConstants({ root: ROOT, paths: [CONSTANTS, TUNER], auto: false });
    useRobotStore.getState().setRobot((cfg) => bindRobotConstant(cfg, "gearing", { expression: "frc.robot.generated.TunerConstants.kDriveGearRatio", value: 6.75 }));
    const tuner = SOURCES[TUNER];
    try {
      SOURCES[TUNER] = tuner.replace("6.75", "8.14");
      await refreshRobotConstants();
      expect(useRobotStore.getState().config.modules.every((module) => module.gearing === "8.14")).toBe(true);
      delete SOURCES[TUNER];
      await refreshRobotConstants();
      expect(constantsBlocker()).toBe("TunerConstants.java: Source file not found");
    } finally { SOURCES[TUNER] = tuner; }
  });

  it("resolves setup read-back constants from every connected file", async () => {
    await connectRobotConstants({ root: ROOT, paths: [CONSTANTS, TUNER], auto: false });
    const catalog = (await readConnectedConstants(ROOT))!;
    const values = sourceConstantValues("package frc.robot.subsystems;\nimport frc.robot.Constants;\nimport static frc.robot.generated.TunerConstants.*;", catalog);
    expect(values["Constants.robotMassKg"]).toBe(54);
    expect(values.kDriveGearRatio).toBe(6.75);
    expect(values["frc.robot.generated.TunerConstants.kDriveGearRatio"]).toBe(6.75);
    expect(await readConnectedConstants("/elsewhere")).toBeNull();
  });

  it("names Python constants as a source's imports spell them", () => {
    const catalog = mergeCatalogs([catalogConstantsFile("subsystems/drive/tuner_constants.py",
      "class TunerConstants:\n    speed_at_12_volts: units.meters_per_second = 5.69\n"), catalogConstantsFile("constants.py", "ROBOT_MASS_KG = 54\n")]);
    expect(catalog.constants.map((entry) => entry.name)).toEqual(["TunerConstants.speed_at_12_volts", "constants.ROBOT_MASS_KG"]);
    const values = sourceConstantValues("import constants\nfrom subsystems.drive.tuner_constants import TunerConstants as Tuner\n", catalog);
    expect(values["constants.ROBOT_MASS_KG"]).toBe(54);
    expect(values["Tuner.speed_at_12_volts"]).toBe(5.69);
    expect(sourceConstantValues("from .tuner_constants import *\n", catalog)["TunerConstants.speed_at_12_volts"]).toBe(5.69);
    expect(sourceConstantValues("# from subsystems.drive.tuner_constants import TunerConstants as Tuner\n", catalog)["Tuner.speed_at_12_volts"]).toBeUndefined();
  });

  it("names C++ constants of an included header qualified, or without a namespace the source uses", () => {
    const catalog = mergeCatalogs([catalogConstantsFile("include/Constants.h", "namespace constants {\nconstexpr double kRobotMassKg = 54;\n}\n")]);
    expect(catalog.constants[0].name).toBe("constants::kRobotMassKg");
    expect(sourceConstantValues("#include \"Constants.h\"\nauto config = tempo::TempoConfig{}.with_mass(constants::kRobotMassKg);", catalog)["constants::kRobotMassKg"]).toBe(54);
    expect(sourceConstantValues("#include \"Constants.h\"\nusing namespace constants;\nauto config = tempo::TempoConfig{}.with_mass(kRobotMassKg);", catalog).kRobotMassKg).toBe(54);
    expect(sourceConstantValues("using namespace constants;\nauto config = tempo::TempoConfig{}.with_mass(kRobotMassKg);", catalog).kRobotMassKg).toBeUndefined();
  });

  it("reads a C++ project's headers from src/main", async () => {
    expect(constantsBase("/robot/src/main/cpp")).toBe("/robot/src/main");
    expect(constantsBase(ROOT)).toBe(ROOT);
    useSettingsStore.setState({ codebaseDir: "/robot/src/main/cpp", defaultLang: "cpp" });
    vi.mocked(readCodeFile).mockResolvedValue("namespace constants { constexpr double kRobotMassKg = 54; }");
    await connectRobotConstants({ root: "/robot/src/main/cpp", paths: ["include/Constants.h"], auto: false });
    expect(readCodeFile).toHaveBeenCalledWith("/robot/src/main", "include/Constants.h");
  });
});

describe("finding constants files", () => {
  it("offers files named for constants that declare numbers, a plain Constants first", async () => {
    SOURCES["frc/robot/ArmConstants.java"] = "package frc.robot;\npublic class ArmConstants {\n  public static final double kLength = 0.5;\n}";
    SOURCES["frc/robot/FieldConstants.java"] = "package frc.robot;\npublic class FieldConstants {\n  public static final double a = 1, b = 2;\n}";
    try {
      const found = await findConstantsFiles(ROOT, "java", lister(["frc/robot/Robot.java", TUNER, "frc/robot/ArmConstants.java", CONSTANTS,
        "frc/robot/FieldConstants.java", "test/frc/robot/TestConstants.java"]));
      expect(found).toEqual([{ path: CONSTANTS, resolved: 2, public: 2 }, { path: TUNER, resolved: 2, public: 1 }]);
    } finally { delete SOURCES["frc/robot/ArmConstants.java"]; delete SOURCES["frc/robot/FieldConstants.java"]; }
  });

  it("connects what it finds and keeps it found; a hand-picked or disconnected project is left alone", async () => {
    await autoConnectConstants(lister([CONSTANTS, TUNER]));
    expect(useConstantStore.getState().connection).toEqual({ root: ROOT, paths: [CONSTANTS, TUNER], auto: true });
    await autoConnectConstants(lister([CONSTANTS]));
    expect(useConstantStore.getState().connection?.paths).toEqual([CONSTANTS]);
    await connectRobotConstants({ root: ROOT, paths: [TUNER], auto: false });
    await autoConnectConstants(lister([CONSTANTS, TUNER]));
    expect(useConstantStore.getState().connection?.paths).toEqual([TUNER]);
    disconnectRobotConstants();
    await autoConnectConstants(lister([CONSTANTS, TUNER]));
    expect(useConstantStore.getState().connection).toBeNull();
  });

  it("leaves a connection made by hand while it searches, even one still reading its file", async () => {
    let finish!: (paths: string[]) => void, read!: (source: string) => void;
    const slow = { list: vi.fn(() => new Promise<string[]>((resolve) => { finish = resolve; })) };
    const search = autoConnectConstants(slow);
    vi.mocked(readCodeFile).mockImplementationOnce(() => new Promise<string>((resolve) => { read = resolve; }));
    const manual = connectRobotConstants({ root: ROOT, paths: [TUNER], auto: false });
    finish([CONSTANTS, TUNER]);
    await search;
    read(SOURCES[TUNER]);
    await manual;
    expect(useConstantStore.getState().connection).toEqual({ root: ROOT, paths: [TUNER], auto: false });
  });
});

it("matches an absolute Python import to the module of that exact name first", () => {
  const catalog = mergeCatalogs([catalogConstantsFile("constants.py", "MASS = 50\n"), catalogConstantsFile("subsystems/constants.py", "MASS = 60\n")]);
  expect(sourceConstantValues("import constants\n", catalog)["constants.MASS"]).toBe(50);
  expect(sourceConstantValues("from subsystems import constants\nimport subsystems.constants as sub\n", catalog)["sub.MASS"]).toBe(60);
});

describe("the one declaration a name means", () => {
  const cpp = (header: string) => mergeCatalogs([catalogConstantsFile("include/Constants.h", header)]);
  const TWO = "namespace a {\nconstexpr double kMass = 45;\n}\nnamespace b {\nconstexpr double kMass = 60;\n}\n";

  it("finds a C++ name in the config's own namespace before one a using-directive brings in", () => {
    const source = "#include \"Constants.h\"\nusing namespace b;\nnamespace a {\ninline const tempo::TempoConfig kConfig = tempo::TempoConfig{}.with_mass(kMass);\n}\n";
    expect(sourceConstantScope(source, cpp(TWO), "cpp")).toMatchObject({ values: { kMass: 45 }, references: { kMass: "a.kMass" } });
    const outside = "#include \"Constants.h\"\nusing namespace b;\nnamespace setup {\ninline const tempo::TempoConfig kConfig = tempo::TempoConfig{}.with_mass(kMass);\n}\n";
    expect(sourceConstantScope(outside, cpp(TWO), "cpp").references.kMass).toBe("b.kMass");
  });

  it("leaves a C++ name two using-directives could mean, or one the source declares itself, unresolved", () => {
    const both = "#include \"Constants.h\"\nusing namespace a;\nusing namespace b;\nauto config = tempo::TempoConfig{}.with_mass(kMass);\n";
    expect(sourceConstantScope(both, cpp(TWO), "cpp").values.kMass).toBeUndefined();
    const own = "#include \"Constants.h\"\nusing namespace a;\nconstexpr double kMass = 50;\nauto config = tempo::TempoConfig{}.with_mass(kMass);\n";
    expect(sourceConstantScope(own, cpp(TWO), "cpp").values.kMass).toBeUndefined();
    const alias = "#include \"Constants.h\"\nnamespace c = b;\nauto config = tempo::TempoConfig{}.with_mass(c::kMass);\n";
    expect(sourceConstantScope(alias, cpp(TWO), "cpp").references["c::kMass"]).toBe("b.kMass");
  });

  it("follows a Python module's imports, never an equal value in another module", () => {
    const catalog = mergeCatalogs([catalogConstantsFile("constants.py", "MASS = 45\n"), catalogConstantsFile("subsystems/constants.py", "MASS = 45\n")]);
    expect(sourceConstantScope("import constants\n", catalog, "python").references["constants.MASS"]).toBe("constants.MASS");
    expect(sourceConstantScope("import constants as C\n", catalog, "python").references["C.MASS"]).toBe("constants.MASS");
    expect(sourceConstantScope("from subsystems.constants import MASS as M\n", catalog, "python").references.M).toBe("subsystems.constants.MASS");
    // a relative import names whichever module sits beside the file, which the file alone does not say.
    expect(sourceConstantScope("from .constants import MASS\n", catalog, "python").values.MASS).toBeUndefined();
    // a name the module binds again means neither.
    expect(sourceConstantScope("from constants import MASS\nMASS = 50\n", catalog, "python").values.MASS).toBeUndefined();
  });

  it("reads a Python constant a unit hint annotates as the number the module holds", () => {
    const catalog = mergeCatalogs([catalogConstantsFile("constants.py", "from wpimath import units\nFRAME: units.inches = 27.5\n")]);
    expect(catalog.constants[0].value).toBeCloseTo(0.6985);
    expect(sourceConstantScope("import constants\n", catalog, "python")).toMatchObject({ values: { "constants.FRAME": 27.5 },
      references: { "constants.FRAME": "(constants.FRAME / 0.0254)" } });
  });

  it("follows Java's imports, and leaves a class name two wildcards could mean unresolved", () => {
    const catalog = mergeCatalogs([catalogConstantsFile("frc/robot/Constants.java", "package frc.robot;\npublic class Constants {\n  public static final double MASS = 45;\n}\n"),
      catalogConstantsFile("frc/robot/drive/Constants.java", "package frc.robot.drive;\npublic class Constants {\n  public static final double MASS = 45;\n}\n")]);
    expect(sourceConstantScope("package frc.robot;\n", catalog, "java").references["Constants.MASS"]).toBe("frc.robot.Constants.MASS");
    expect(sourceConstantScope("package frc.robot;\nimport frc.robot.drive.Constants;\n", catalog, "java").references["Constants.MASS"]).toBe("frc.robot.drive.Constants.MASS");
    expect(sourceConstantScope("package frc.setup;\nimport frc.robot.*;\nimport frc.robot.drive.*;\n", catalog, "java").values["Constants.MASS"]).toBeUndefined();
  });
});
