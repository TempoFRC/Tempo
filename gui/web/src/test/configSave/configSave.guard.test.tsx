import { beforeEach, describe, expect, it, vi } from "vitest";
vi.mock("../../features/robot/constantStore", async (original) => ({ ...(await original<typeof import("../../features/robot/constantStore")>()),
  readConnectedConstants: vi.fn(async () => null), sourceConstantValues: vi.fn(() => ({})) }));
import { applySpans, ChainEditConflict } from "../../features/robot/code/chainEdit";
import { pathLimitsForCode } from "../../features/robot/defaultLimits";
import { robotSetupCode } from "../../features/robot/code/robotSetupCode";
import { respellForYear } from "../../features/robot/code/yearSpelling";
import { checkConfigSave, ConfigSaveError } from "../../features/robotCode/configGuard";
import { editedSetupFile } from "../../features/robotCode/setupEdit";
import { moveMarkedBlock } from "../../features/robotCode/placeActions";
import { previewRobotProject } from "../../features/robotCode/projectSync";
import { blockSpots } from "../../features/robotCode/setupBlock";
import { checkReadBack, disk, installFlow, pathOf, robot, setHome, setupFile, useReadBackStore, useRobotStore, useSettingsStore, writeCodeFileNow, writeRobotProject } from "./flowHarness";
import { edit, file, frame, M, mass, O, read, swerve, type L, type Session } from "./harness";

const LANGUAGES: L[] = ["java", "python", "cpp"];
const COMMENT: Record<L, string> = { java: "// weighed", python: "# weighed", cpp: "// weighed" };
const held = (l: L) => l === "java" ? ".withLag(kLag::get)" : l === "python" ? ".with_lag(k_lag.get)" : ".with_lag(kLag)";

/** a save of `s` into `text`, as it goes to the guard. */
function saved(s: Session, text: string) {
  const limits = pathLimitsForCode(s.limits, s.cfg);
  const made = robotSetupCode(s.cfg, s.lang, "2026", limits);
  const after = editedSetupFile(text, s.lang, "2026", made.config, made.imports, undefined, made.edit ? made.edit.inserted : null)!;
  const check = (other = after) => checkConfigSave({ file: "Setup", lang: s.lang, year: "2026", config: s.cfg, limits, before: text, after: other, block: false, edit: made.edit });
  return { after, check };
}

describe("one list of edits", () => {
  it("applies spans in one pass over the original", () => {
    expect(applySpans("abcdef", [{ start: 4, end: 5, text: "E" }, { start: 1, end: 2, text: "BB" }, { start: 3, end: 3, text: "+" }])).toBe("aBBc+dEf");
  });
  it("keeps insertions at one place in the order they were made", () => {
    expect(applySpans("ab", [{ start: 1, end: 1, text: "1" }, { start: 1, end: 1, text: "2" }])).toBe("a12b");
  });
  it("stops at two edits that overlap", () => {
    expect(() => applySpans("abcdef", [{ start: 1, end: 4, text: "x" }, { start: 2, end: 3, text: "y" }])).toThrow(ChainEditConflict);
  });
});

describe.each(LANGUAGES)("the write guard on %s", (lang) => {
  const source = () => file(lang, [M[lang], O[lang], COMMENT[lang], mass(lang, 54), frame(lang), held(lang)]);
  const session = () => edit(read(source(), lang), { mass: "60 kg" });

  it("passes a save that reads back as the GUI holds", () => {
    const { check } = saved(session(), source());
    expect(check).not.toThrow();
  });
  it("stops text that reads as another value", () => {
    const { after, check } = saved(session(), source());
    expect(() => check(after.replace(mass(lang, 60), mass(lang, 61)))).toThrow(ConfigSaveError);
  });
  it("stops text still holding the old value of a small edit", () => {
    const small = edit(read(source(), lang), { mass: "54.05 kg" });
    const { after, check } = saved(small, source());
    expect(after).toContain(mass(lang, 54.05));
    expect(check).not.toThrow();
    expect(() => check(after.replace(mass(lang, 54.05), mass(lang, 54)))).toThrow(ConfigSaveError);
  });
  it("stops a changed byte outside the statement", () => {
    const { after, check } = saved(session(), `${lang === "python" ? "# header\n" : "// header\n"}${source()}`);
    expect(() => check(after.replace("header", "headed"))).toThrow(ConfigSaveError);
  });
  it("stops a changed byte in the statement outside what was edited", () => {
    const { after, check } = saved(session(), source());
    expect(() => check(after.replace(lang === "java" ? ".withFrame(0.66, 0.66)" : ".with_frame(0.66, 0.66)", lang === "java" ? ".withFrame(0.66,0.66)" : ".with_frame(0.66,0.66)"))).toThrow(ConfigSaveError);
  });
  it("stops text that lost a setting read-back would fill in from the GUI", () => {
    const { after, check } = saved(session(), source());
    expect(() => check(after.replace(mass(lang, 60), ""))).toThrow(ConfigSaveError);
    expect(() => check(after.replace(frame(lang), ""))).toThrow(ConfigSaveError);
  });
  it("stops text that lost a kept call or a comment", () => {
    const { after, check } = saved(session(), source());
    expect(() => check(after.replace(held(lang), ""))).toThrow(ConfigSaveError);
    expect(() => check(after.replace(COMMENT[lang], ""))).toThrow(ConfigSaveError);
  });
});

describe("what the guard allows a change of year to touch", () => {
  const python = "from wpimath import units\nfrom team_units import inches_to_meters\n\nCONFIG = (TempoConfig()\n    .with_module(k_module)\n    .with_mass(units.lbsToKilograms(120))\n    .with_frame(inches_to_meters(26), inches_to_meters(26)))\n";
  const check = (text: string, after: string, year: "2026" | "2027", respelled = false) => {
    const s = read(text, "python");
    const limits = pathLimitsForCode(s.limits, s.cfg);
    return () => checkConfigSave({ file: "Setup", lang: "python", year, config: s.cfg, limits, before: text, after, block: false, edit: null, respelled });
  };
  it("stops a team helper respelled on a save with no change of year", () => {
    expect(check(python, python.replaceAll("inches_to_meters", "inchesToMeters").replace("from team_units import inchesToMeters", "from team_units import inches_to_meters"), "2026")).toThrow(ConfigSaveError);
  });
  it("stops a team helper respelled during a change of year", () => {
    const moved = python.replace("units.lbsToKilograms", "units.lbs_to_kilograms");
    expect(check(python, moved, "2027", true)).not.toThrow();
    expect(check(python, moved.replaceAll("inches_to_meters(", "inchesToMeters("), "2027", true)).toThrow(ConfigSaveError);
  });
  it("stops a WPILib name respelled with no recorded change of year", () => {
    const moved = python.replace("units.lbsToKilograms", "units.lbs_to_kilograms");
    expect(check(python, moved, "2026")).toThrow(ConfigSaveError);
    expect(check(python, moved, "2027")).toThrow(ConfigSaveError);
  });
});

describe("a save the guard stops", () => {
  installFlow();
  beforeEach(() => useSettingsStore.getState().update({ defaultLang: "java" }));

  it("leaves the file alone, keeps the GUI's edit, and says what to change", async () => {
    const path = pathOf("java");
    await writeRobotProject([setupFile()]);
    disk.set(path, disk.get(path)!.replace(/\.withModule\(.*\)\n/, ".withModule(kModule)\n"));
    await checkReadBack(["config"]);
    const before = disk.get(path)!;
    // the Robot screen locks the type beside a held module, so this edit reaches the save only from elsewhere.
    useRobotStore.getState().setRobot({ drivetrainType: "differential" });
    await expect(writeCodeFileNow(setupFile())).rejects.toThrow(/Tempo couldn't save the robot config to TempoSetup\.java\. The file is unchanged and the edit stays in Tempo/);
    expect(disk.get(path)).toBe(before);
    expect(robot().drivetrainType).toBe("differential");
    expect(useReadBackStore.getState().status.config?.state ?? "none").not.toBe("conflict");
    // the next read of the unchanged file doesn't take the edit back.
    await checkReadBack(["config"]);
    expect(robot().drivetrainType).toBe("differential");
    expect(disk.get(path)).toBe(before);
  });

  it("refuses a move in Place while a conflict is open", async () => {
    const TEAM = "frc/robot/subsystems/Drive.java";
    disk.set(TEAM, "package frc.robot.subsystems;\n\npublic class Drive {\n    private int x = 1;\n\n    private int z = 3;\n}\n");
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    disk.set(TEAM, disk.get(TEAM)!.replace(".withMass(62)", ".withMass(65)"));
    await checkReadBack(["config"]);
    const shown = disk.get(TEAM)!;
    const spots = blockSpots(shown, "java", "config")!;
    await expect(moveMarkedBlock(setupFile(), spots.slots.find((_slot, index) => index !== spots.own)!, shown)).rejects.toThrow(/has edits Tempo hasn't taken/);
    expect(disk.get(TEAM)).toBe(shown);
    expect(robot().mass).toBe("70 kg");
  });

  it("leaves a block edited since Tempo wrote it when the config moves", async () => {
    const TEAM = "frc/robot/subsystems/Drive.java", OTHER = "frc/robot/subsystems/Other.java";
    const body = (name: string) => `package frc.robot.subsystems;\n\npublic class ${name} {\n    private int x = 1;\n\n    private int z = 3;\n}\n`;
    disk.set(TEAM, body("Drive"));
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(OTHER, body("Other"));
    setHome("setup", { path: OTHER, kind: "block" });
    const edited = disk.get(TEAM)!.replace(".withMass(62)", ".withMass(63)");
    disk.set(TEAM, edited);
    const result = await writeRobotProject([setupFile()]);
    expect(disk.get(TEAM)).toBe(edited);
    expect(result.moved.left).toEqual(["Drive.java"]);
  });

  it("shows the reason on the Code screen before any write", async () => {
    const path = pathOf("java");
    await writeRobotProject([setupFile()]);
    disk.set(path, disk.get(path)!.replace(/\.withModule\(.*\)\n/, ".withModule(kModule)\n"));
    await checkReadBack(["config"]);
    useRobotStore.getState().setRobot({ drivetrainType: "differential" });
    const [preview] = await previewRobotProject([setupFile()]);
    expect(preview.error).toMatch(/Tempo couldn't save the robot config/);
    expect(preview.error).toContain(".withTank");
  });

  it("stops a change of drivetrain the team's kept call can't follow", async () => {
    const path = pathOf("java");
    await writeRobotProject([setupFile()]);
    disk.set(path, disk.get(path)!.replace(/\.withModule\(.*\)\n/, ".withModule(kModule)\n").replace(".withFrame(0.66, 0.66)", ".withFrame(0.66,   0.66)"));
    await checkReadBack(["config"]);
    const before = disk.get(path)!;
    useRobotStore.getState().setRobot({ drivetrainType: "differential" });
    await expect(writeCodeFileNow(setupFile())).rejects.toThrow(/Change .*\.withTank.* in the file by hand/);
    expect(disk.get(path)).toBe(before);
    expect(robot().drivetrainType).toBe("differential");
  });
});

describe("a no-change save", () => {
  const body = [M.java, O.java, ".withMass(54)", ".withFrame(0.66, 0.66)"];
  const wrapped = (lines: string[]) => `public final class T {\n    public static final TempoConfig CONFIG = new TempoConfig()\n${lines.map((line) => `        ${line}`).join("\n")};\n}\n`;
  const untouched = (source: string, lang: L = "java") => {
    const s = read(source, lang);
    const made = robotSetupCode(s.cfg, lang, "2026", pathLimitsForCode(s.limits, s.cfg));
    return editedSetupFile(source, lang, "2026", made.config, "", undefined, "");
  };
  it("keeps a Java text block with lines left of the chain", () => {
    const block = '.withTelemetry(Log.of("""\n  left of the chain\n\t\ttabbed\n    """))';
    expect(untouched(wrapped([...body, block]))).toBe(wrapped([...body, block]));
  });
  it("keeps mixed line endings", () => {
    const source = wrapped(body).replace(".withMass(54)\n", ".withMass(54)\r\n");
    expect(untouched(source)).toBe(source);
  });
  it("keeps trailing spaces and blank lines in the chain", () => {
    const source = wrapped([...body.slice(0, 2), ".withMass(54)   ", "", ".withFrame(0.66, 0.66)"]);
    expect(untouched(source)).toBe(source);
  });
  it("keeps a Python triple-quoted string and a C++ raw string", () => {
    const python = file("python", [...swerve("python"), '.with_telemetry(Log("""\nleft\n  """))']);
    expect(untouched(python, "python")).toBe(python);
    const cpp = file("cpp", [...swerve("cpp"), '.with_telemetry(Log{R"(\nleft )"})']);
    expect(untouched(cpp, "cpp")).toBe(cpp);
  });
  it("changes one byte range around a text block", () => {
    const block = '.withTelemetry(Log.of("""\n  left of the chain\n    """))';
    const source = wrapped([...body, block]);
    const s = edit(read(source, "java"), { mass: "60 kg" });
    const made = robotSetupCode(s.cfg, "java", "2026", pathLimitsForCode(s.limits, s.cfg));
    expect(editedSetupFile(source, "java", "2026", made.config, "", undefined, "")).toBe(source.replace(".withMass(54)", ".withMass(60)"));
  });
});

describe("a parenthesized wpimath import on a year change", () => {
  it("moves to the year's module and keeps its layout", () => {
    const text = "from wpimath.geometry import (\n    Translation2d,  # the offsets\n    Rotation2d,\n)\n";
    expect(respellForYear(text, "python", "2027")).toBe("from wpimath import (\n    Translation2d,  # the offsets\n    Rotation2d,\n)\n");
  });
  it("comes back to one 2026 module", () => {
    expect(respellForYear("from wpimath import (\n    Translation2d,\n    Rotation2d,\n)\n", "python", "2026")).toBe("from wpimath.geometry import (\n    Translation2d,\n    Rotation2d,\n)\n");
  });
  it("splits names from several 2026 modules", () => {
    expect(respellForYear("from wpimath import (\n    Translation2d,\n    DCMotor,\n)\n", "python", "2026"))
      .toBe("from wpimath.geometry import Translation2d\nfrom wpimath.system.plant import DCMotor\n");
  });
  it("reports a name it has no module for", () => {
    const unknown = new Set<string>();
    const text = "from wpimath import (\n    Translation2d,\n    Mystery,\n)\n";
    expect(respellForYear(text, "python", "2026", unknown)).toBe(text);
    expect([...unknown]).toEqual(["from wpimath import Translation2d, Mystery"]);
  });
});
