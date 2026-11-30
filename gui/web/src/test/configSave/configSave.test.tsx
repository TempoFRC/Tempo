import { beforeEach, describe, expect, it } from "vitest";
import { cleanup, fireEvent, render, screen, within } from "@testing-library/react";
import { RobotConfig } from "../../features/robot/RobotConfig";
import { DEFAULT_ROBOT, migrateRobot, useRobotStore, type RobotConfig as RobotCfg } from "../../features/robot/robotStore";
import { robotSetupCode } from "../../features/robot/code/robotSetupCode";
import { importedPathLimits, pathLimitsForCode } from "../../features/robot/defaultLimits";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { discoverRobotConfig } from "../../features/sync/configSource";
import { configureCalls, type SetupReference } from "../../features/robotCode/configureCall";
import { connection, type ConfigureFacts } from "../../features/robotCode/configureScan";
import { edit, file, frame, M, mass, O, read, swerve, write, type L } from "./harness";

const code = (lang: L = "java") => { const { config } = useRobotStore.getState(); return robotSetupCode(config, lang, "2026", pathLimitsForCode(useSettingsStore.getState(), config)).config; };
function open(source: string, lang: L = "java", constants?: Record<string, number>) {
  const initial = useSettingsStore.getInitialState();
  const found = discoverRobotConfig(source, lang, structuredClone(DEFAULT_ROBOT), constants)!;
  useSettingsStore.setState({ ...initial, defaultLang: lang, units: "m", ...importedPathLimits(found.defaults, initial, found.config, found.heldLimits) }, true);
  useRobotStore.setState({ config: found.config });
  render(<RobotConfig />);
}
const type = (name: string, value: string) => { const box = screen.getByRole("textbox", { name }); fireEvent.focus(box); fireEvent.change(box, { target: { value } }); fireEvent.blur(box); };
const replanning = (name: "On" | "Off") => fireEvent.click(within(screen.getByRole("radiogroup", { name: "Replanning" })).getByRole("radio", { name }));
const wheel = (c: RobotCfg) => ({ ...c, modules: c.modules.map((m) => ({ ...m, wheel: "0.05 m" })) });
const java = (s: string) => `public final class T {\n    ${s.replace(/\n/g, "\n    ")}\n}\n`;
beforeEach(() => cleanup());

describe("held tunables", () => {
  it("02 clearing kD keeps a held kP", () => {
    open(file("java", swerve("java", ".withPID(new PIDConstants(kP, 0, 0.1), new PIDConstants(6, 0, 0))")));
    type("Translation kD", "");
    expect(code()).toContain("kP");
  });
  it("03 clearing heading tolerance keeps a held position tolerance", () => {
    open(file("java", swerve("java", ".withTolerance(kTol, Degrees.of(2))")));
    type("Heading tolerance", "");
    expect(code()).toContain("kTol");
  });
  it("04 replanning off then on keeps the team's rate and blend", () => {
    open(file("java", swerve("java", ".withReplanning(new ReplanningConfigs().rate(Constants.kRate).blend(0.2))")), "java", { "Constants.kRate": 20 });
    replanning("Off"); replanning("On");
    expect(code()).toContain("Constants.kRate");
    expect(code()).toContain(".blend(0.2)");
  });
});

describe("values and parsers", () => {
  it("07 Python keyword gains", () => {
    const s = read(file("python", swerve("python", ".with_pid(PIDConstants(9, kd=0.1), PIDConstants(7))")), "python");
    expect(s.cfg.tuning?.pid?.translation.d).toBe(0.1);
    const after = edit(s, (c) => ({ ...c, tuning: { ...c.tuning, pid: { ...c.tuning!.pid!, translation: { ...c.tuning!.pid!.translation, p: 10 } } } }));
    expect(write(after).config).not.toMatch(/kd=0\.1, 0\)/);
  });
  it("07b C++ designated gains", () => {
    const s = read(file("cpp", swerve("cpp", ".with_pid(tempo::PidConstants{.kp = 9, .kd = 0.1}, tempo::PidConstants{7})")), "cpp");
    const after = edit(s, (c) => ({ ...c, tuning: { ...c.tuning, pid: { ...c.tuning!.pid!, rotation: { ...c.tuning!.pid!.rotation, p: 8 } } } }));
    expect(write(after).config).not.toContain(".kd = 0.1, 0}");
  });
  it("08 Python floor division", () => {
    expect(read(file("python", swerve("python").map((c) => c.startsWith(".with_mass") ? ".with_mass(108 // 2)" : c)), "python").cfg.mass).toBe("54 kg");
  });
  it("09 a unit stator with a plain supply stays compilable", () => {
    const s = read(file("java", [".withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), Amps.of(60)).supplyCurrentLimit(40))", O.java, mass("java", 54), frame("java")]), "java");
    expect(write(edit(s, wheel)).config).not.toContain("Amps.of(60), 40)");
  });
  it("10a Python keeps a Tempo import a read value uses", () => {
    const s = read(`from tempo import TempoConfig, SwerveModules, Distances\nfrom wpimath.system.plant import DCMotor\n\n\n${file("python", swerve("python").map((c) => c.startsWith(".with_frame") ? ".with_frame(Distances.inches(26), Distances.inches(26))" : c))}`, "python");
    expect(write(edit(s, { obstacleMarginM: 0.2 })).imports).toContain("Distances");
  });
  it("10b Java keeps a wildcard Tempo import a kept line uses", () => {
    const s = read(`import com.tempo.config.*;\n\n${file("java", [M.java, O.java, mass("java", 54), ".withFootprint(RobotFootprint.circle(0.4))"])}`, "java");
    expect(write(edit(s, { obstacleMarginM: 0.2 })).imports).toMatch(/RobotFootprint|com\.tempo\.config\.\*/);
  });
  it("22 a unit conversion keeps the entered value", () => {
    const s = read(file("java", swerve("java", ".withTolerance(0.03, Degrees.of(2))")), "java");
    const text = write(edit(s, (c) => ({ ...c, tuning: { ...c.tuning, toleranceRad: 0.005 } }))).config;
    const degrees = Number(/Degrees\.of\(([^)]+)\)/.exec(text)![1]);
    expect(Math.abs(degrees * Math.PI / 180 - 0.005) / 0.005).toBeLessThan(0.01);
  });
  it("22b Java octal literal", () => {
    expect(read(file("java", swerve("java").map((c) => c.startsWith(".withMass") ? ".withMass(010)" : c)), "java").cfg.mass).toBe("8 kg");
  });
});

describe("lines", () => {
  it("13 a tank estimate follows the gearing after a hand edit", () => {
    const tank = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "differential" as const };
    const s = { cfg: tank, limits: { maxV: 4, maxA: 3, maxC: 5, autoPathLimits: true }, lang: "java" as const, year: "2026" as const };
    const r = read(java(write(s).config.replace(/\.withMass\([^)]*\)/, ".withMass(70)")), "java", tank);
    const gear = (c: typeof tank) => ({ ...c, differential: { left: { ...c.differential.left, gearing: "10" }, right: { ...c.differential.right, gearing: "10" } } });
    const speed = (t: string) => /topSpeed\([^)]*\)/.exec(t)![0];
    expect(speed(write(edit(r, gear as never)).config)).toBe(speed(write(edit(s, gear as never)).config));
  });
  it("14 the later of two calls keeps its value", () => {
    const s = read(file("java", [...swerve("java").filter((c) => !c.startsWith(".withMass")), ".withMass(kMass)", ".withMass(54)"]), "java");
    expect(write(edit(s, { obstacleMarginM: 0.2 })).config).toContain(".withMass(54)");
  });
  it("15 a second drivetrain does not delete the first", () => {
    const s = read(file("java", [...swerve("java"), ".withTank(kTank)"]), "java");
    expect(write(edit(s, { obstacleMarginM: 0.2 })).config).toContain(".withModule(");
  });
  it("16 a side override the team removed stays removed", () => {
    const first = read(file("java", swerve("java", ".withBumpers(new BumperConfigs().thickness(0.083).backThickness(0.09))")), "java");
    const second = read(file("java", swerve("java", ".withBumpers(new BumperConfigs().thickness(kBumper).roundCorners(0.02))")), "java", first.cfg);
    expect(write(edit(second, (c) => ({ ...c, bumper: { ...c.bumper, radius: "0.03 m" } }))).config).not.toContain("backThickness");
  });
  it("17a an edited mass reaches the code or the field is locked", () => {
    open(file("python", [M.python, O.python, ".with_mass(ROBOT_MASS)", frame("python")]), "python");
    const box = screen.queryByRole("textbox", { name: /mass/i });
    if (box) { fireEvent.focus(box); fireEvent.change(box, { target: { value: "70" } }); fireEvent.blur(box); }
    expect(!box || !code("python").includes("ROBOT_MASS")).toBe(true);
  });
  it("17b a drivetrain switch with a kept module keeps the offsets and writes what the screen shows", () => {
    const s = read(file("java", [".withModule(kModule)", O.java, mass("java", 54), frame("java")]), "java");
    const text = write(edit(s, { drivetrainType: "differential" })).config;
    expect(text.includes(".withTank(") || text.includes(".withModuleOffsets(")).toBe(true);
  });
  it("18 a frame line the team deleted stays deleted", () => {
    const first = read(file("java", swerve("java")), "java");
    const second = read(file("java", [M.java, O.java, mass("java", 54)]), "java", first.cfg);
    expect(write(edit(second, { obstacleMarginM: 0.2 })).config).not.toContain(".withFrame(");
  });
  it("19a a block comment keeps its indent across saves", () => {
    const comment = "/* first line\n         second line */";
    let s = read(file("java", [M.java, O.java, mass("java", 54), comment, frame("java")]), "java");
    const once = write(edit(s, { obstacleMarginM: 0.2 })).config;
    s = read(java(once), "java", s.cfg);
    const twice = write(edit(s, { obstacleMarginM: 0.3 })).config;
    const indent = (t: string) => /\n( *)second line/.exec(t)![1].length;
    expect(indent(twice)).toBe(indent(once));
  });
  it("19b a comment stays with the call under it", () => {
    const s = read(file("java", [M.java, O.java, ".withPID(kP::get, kR::get)", "// 125 lb with battery", mass("java", 54), frame("java")]), "java");
    const lines = write(edit(s, { obstacleMarginM: 0.2 })).config.split("\n");
    expect(lines[lines.findIndex((l) => l.includes("125 lb")) + 1]).toContain("withMass");
  });
  it("20a a year change respells a kept unit import", () => {
    const s = read(`import static edu.wpi.first.units.Units.Inches;\n${file("java", swerve("java").map((c) => c.startsWith(".withFrame") ? ".withFrame(Inches.of(26), Inches.of(26))" : c))}`, "java");
    expect(write(edit({ ...s, year: "2027", respell: true }, { obstacleMarginM: 0.2 })).imports).not.toContain("edu.wpi.first");
  });
  it("20b a year change respells a kept RobotPy converter", () => {
    const s = read(`from wpimath import units\n${file("python", swerve("python").map((c) => c.startsWith(".with_frame") ? ".with_frame(units.inchesToMeters(26), units.inchesToMeters(26))" : c))}`, "python");
    expect(write(edit({ ...s, year: "2027", respell: true }, { obstacleMarginM: 0.2 })).config).toContain("inches_to_meters");
  });
});

describe("configure call", () => {
  const ref: SetupReference = { expression: "Constants.CONFIG", imports: "", matches: /(?:^|\.)Constants\.CONFIG$/ };
  it("21a an anonymous check is a check", () => {
    const src = "Tempo.configure(this::getPose, this::resetPose, this::speeds, this::drive, Constants.CONFIG, new BooleanSupplier() { public boolean getAsBoolean() { return red; } });";
    expect(configureCalls(src, "java", ref)[0].alliance.kind).not.toBe("none");
  });
  it("21b an old record keeps its alliance check", () => {
    expect(migrateRobot({ ...structuredClone(DEFAULT_ROBOT), shouldFlip: "AllianceUtil::isRed" } as never).isRedAlliance).toBe("AllianceUtil::isRed");
  });
  it("21c a call in the config's own class is connected", () => {
    const own: SetupReference = { expression: "Drive.CONFIG", imports: "", matches: /(?:^|\.)Drive\.CONFIG$/ };
    const calls = configureCalls("Tempo.configure(this::getPose, this::resetPose, this::speeds, this::drive, CONFIG, this);", "java", own);
    const facts: ConfigureFacts = { root: "/r", own: "Drive.java", marked: [], calls: calls.map((c) => ({ path: "Drive.java", file: "Drive.java", line: c.line, config: c.config, alliance: c.alliance })) };
    expect(connection(facts).state).toBe("connected");
  });
  it("21d a generic comma does not move the config argument", () => {
    const src = "Tempo.configure(this::getPose, this::resetPose, this::speeds, Foo.<A, B>drive(), Constants.CONFIG, this);";
    expect(configureCalls(src, "java", ref)[0].config.kind).toBe("gui");
  });
});
