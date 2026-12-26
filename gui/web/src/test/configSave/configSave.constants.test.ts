// A robot setting the team writes in the config as a constant of its
// connected constants file, read back through the real constants store in
// each language: the value comes from the file, the setting is bound to the
// constant, a change to the constant is followed, and a save keeps the name.
import { beforeEach, describe, expect, it } from "vitest";
import { connectRobotConstants, refreshRobotConstants, useConstantStore } from "../../features/robot/constantStore";
import { deriveConstraints } from "../../features/robot/deriveConstraints";
import { heldSettings } from "../../features/robot/tuning";
import { addToFile, fileSpots, type TeamFile } from "../../features/robotCode/homes";
import { checkReadBack, disk, installFlow, pathOf, robot, setupFile, status, useSettingsStore, writeCodeFileNow, writeRobotProject, type Lang } from "./flowHarness";

interface Case {
  lang: Lang;
  /** the codebase folder settings name, which the connection belongs to. */
  root: string;
  /** the constants file, by its path from the constants base. */
  constants: string;
  /** the file's text with the robot's mass at `mass` kg. */
  source: (mass: number) => string;
  /** the mass call Tempo writes, and the team's edit naming the constant, with the import it needs. */
  written: string;
  edited: string;
  include: string;
  /** what the mass call reads once a write follows a change to the constant: Java names it in full. */
  followed: string;
}

const CASES: Case[] = [
  { lang: "java", root: "/robot/src/main/java", constants: "frc/robot/Constants.java",
    source: (mass) => `package frc.robot;\n\npublic final class Constants {\n  public static final double ROBOT_MASS = ${mass};\n  public static final double WIDTH = 0.7;\n}\n`,
    written: ".withMass(62)", edited: ".withMass(Constants.ROBOT_MASS)", include: "", followed: ".withMass(frc.robot.Constants.ROBOT_MASS)" },
  { lang: "python", root: "/robot", constants: "constants.py",
    source: (mass) => `ROBOT_MASS = ${mass}\nWIDTH = 0.7\n`,
    written: ".with_mass(62)", edited: ".with_mass(constants.ROBOT_MASS)", include: "import constants\n", followed: ".with_mass(constants.ROBOT_MASS)" },
  { lang: "cpp", root: "/robot/src/main/cpp", constants: "include/Constants.h",
    source: (mass) => `#pragma once\n\nnamespace constants {\ninline constexpr double kRobotMass = ${mass};\ninline constexpr double kWidth = 0.7;\n}\n`,
    written: ".with_mass(62)", edited: ".with_mass(constants::kRobotMass)", include: "#include \"Constants.h\"\n",
    followed: ".with_mass(constants::kRobotMass)" },
];

installFlow();
beforeEach(() => {
  useConstantStore.setState({ connection: null, catalog: null, error: null, loading: false });
});

describe.each(CASES)("a $lang config naming a constant of the connected constants file", (entry) => {
  /** the setup file written, the constants file connected, and the team's edit naming the constant read back. */
  async function named(mass = 45) {
    useSettingsStore.getState().update({ defaultLang: entry.lang, codebaseDir: entry.root });
    await writeRobotProject([setupFile()]);
    const name = pathOf(entry.lang).split("/").at(-1)!;
    const path = [...disk.keys()].find((key) => key.split("/").at(-1) === name)!;
    expect(disk.get(path)).toContain(entry.written);
    disk.set(entry.constants, entry.source(mass));
    await connectRobotConstants({ root: entry.root, path: entry.constants });
    const text = disk.get(path)!.replace(entry.written, entry.edited);
    disk.set(path, entry.include ? text.replace(/^((?:\/\/|#)[^\n]*\n)/, `$1${entry.include}`) : text);
    await checkReadBack(["config"]);
    return path;
  }

  it("reads the constant's value, binds the setting to it, and previews with it", async () => {
    await named();
    expect(status()).toMatchObject({ state: "imported" });
    expect(robot().mass).toBe("45 kg");
    expect(robot().constantBindings?.mass).toMatchObject({ value: 45 });
    expect(heldSettings(robot().keptCode, robot().writtenCode, entry.lang).has("mass")).toBe(false);
    const preview = (mass?: string) => JSON.stringify(deriveConstraints(mass ? { ...robot(), mass, constantBindings: undefined } : robot()));
    expect(preview()).toBe(preview("45 kg"));
    expect(preview()).not.toBe(preview("62 kg"));
  });

  it("follows a change to the constant and keeps its name on the next write", async () => {
    const path = await named();
    disk.set(entry.constants, entry.source(50));
    await refreshRobotConstants();
    expect(robot().mass).toBe("50 kg");
    await writeCodeFileNow(setupFile());
    const written = disk.get(path)!;
    expect(written).toContain(entry.followed);
    if (entry.include) expect(written).toContain(entry.include.trim());
    await checkReadBack(["config"]);
    expect(robot().mass).toBe("50 kg");
    expect(robot().constantBindings?.mass).toMatchObject({ value: 50 });
  });
});

describe("the constant a config's name means, as its language resolves it", () => {
  /** the setup file of `lang` written at `root`, with `files` connected as the constants files, and the path the setup file is at. */
  async function project(lang: Lang, root: string, files: Record<string, string>) {
    useSettingsStore.getState().update({ defaultLang: lang, codebaseDir: root });
    await writeRobotProject([setupFile()]);
    const name = pathOf(lang).split("/").at(-1)!;
    const path = [...disk.keys()].find((key) => key.split("/").at(-1) === name)!;
    for (const [file, text] of Object.entries(files)) disk.set(file, text);
    await connectRobotConstants({ root, paths: Object.keys(files), auto: false });
    return path;
  }
  /** the setup file with `edit` applied, read back. */
  async function edited(path: string, edit: (text: string) => string) {
    disk.set(path, edit(disk.get(path)!));
    await checkReadBack(["config"]);
  }

  it("reads a Python constant its unit hint annotates as the number the module holds, converted where the setup converts it", async () => {
    const path = await project("python", "/robot", { "constants.py": "from wpimath import units\n\nFRAME: units.inches = 27.5\n" });
    await edited(path, (text) => text.replace(/^(#[^\n]*\n)/, "$1import constants\nfrom wpimath import units\n")
      .replace(/\.with_frame\([^)]*\)/, ".with_frame(units.inchesToMeters(constants.FRAME), 0.66)"));
    expect(status()).toMatchObject({ state: "imported" });
    expect(robot().drivetrain.width).toBe("0.699 m");
    expect(robot().constantBindings?.frameWidth?.expression).toBe("((constants.FRAME / 0.0254) * 0.0254)");
    disk.set("constants.py", "from wpimath import units\n\nFRAME: units.inches = 30\n");
    await refreshRobotConstants();
    expect(robot().drivetrain.width).toBe("0.762 m");
  });

  it("follows the Python module the setup imports, under its alias, and not an equal constant of another module", async () => {
    const path = await project("python", "/robot", { "constants.py": "MASS = 45\n", "subsystems/constants.py": "MASS = 45\n" });
    await edited(path, (text) => text.replace(/^(#[^\n]*\n)/, "$1import constants as C\n").replace(".with_mass(62)", ".with_mass(C.MASS)"));
    expect(robot().mass).toBe("45 kg");
    expect(robot().constantBindings?.mass?.expression).toBe("constants.MASS");
    disk.set("subsystems/constants.py", "MASS = 50\n");
    await refreshRobotConstants();
    expect(robot().mass).toBe("45 kg");
    disk.set("constants.py", "MASS = 52\n");
    await refreshRobotConstants();
    expect(robot().mass).toBe("52 kg");
  });

  it("finds a C++ name in the config's own namespace before one a using-directive brings in", async () => {
    useSettingsStore.getState().update({ defaultLang: "cpp", codebaseDir: "/robot/src/main/cpp" });
    disk.set("include/Constants.h", "#pragma once\n\nnamespace robot {\ninline constexpr double kMass = 45;\n}\nnamespace other {\ninline constexpr double kMass = 60;\n}\n");
    disk.set("include/RobotContainer.h", "#pragma once\n\n#include \"Constants.h\"\n\nusing namespace other;\n\nnamespace robot {\nclass RobotContainer {\n public:\n  RobotContainer();\n};\n}  // namespace robot\n");
    await connectRobotConstants({ root: "/robot/src/main/cpp", path: "include/Constants.h" });
    const team = (): TeamFile => ({ path: "RobotContainer.h", name: "RobotContainer.h", source: disk.get("include/RobotContainer.h")! });
    await addToFile("setup", team(), fileSpots("setup", "cpp", team()).at(-1)!.key);
    disk.set("include/RobotContainer.h", disk.get("include/RobotContainer.h")!.replace(".with_mass(62)", ".with_mass(kMass)"));
    await checkReadBack(["config"]);
    expect(status()).toMatchObject({ state: "imported" });
    expect(robot().mass).toBe("45 kg");
    expect(robot().constantBindings?.mass?.expression).toBe("robot.kMass");
  });

  it("reads a constant a Python team file imports outside Tempo's config block", async () => {
    useSettingsStore.getState().update({ defaultLang: "python", codebaseDir: "/robot" });
    disk.set("robotcontainer.py", "from constants import ROBOT_MASS\n\n\nclass RobotContainer:\n    def __init__(self):\n        pass\n");
    disk.set("constants.py", "ROBOT_MASS = 45\n");
    await connectRobotConstants({ root: "/robot", path: "constants.py" });
    const team = (): TeamFile => ({ path: "robotcontainer.py", name: "robotcontainer.py", source: disk.get("robotcontainer.py")! });
    await addToFile("setup", team(), fileSpots("setup", "python", team()).at(-1)!.key);
    expect(disk.get("robotcontainer.py")).toContain("# tempo:begin config");
    disk.set("robotcontainer.py", disk.get("robotcontainer.py")!.replace(".with_mass(62)", ".with_mass(ROBOT_MASS)"));
    await checkReadBack(["config"]);
    expect(status()).toMatchObject({ state: "imported" });
    expect(robot().mass).toBe("45 kg");
    expect(robot().constantBindings?.mass?.expression).toBe("constants.ROBOT_MASS");
    disk.set("constants.py", "ROBOT_MASS = 47\n");
    await refreshRobotConstants();
    expect(robot().mass).toBe("47 kg");
  });
});
