import { describe, expect, it } from "vitest";
import { allianceCheck, callWithSetup, configureCalls, configureSnippet, importsFor, isRedAllianceIssue, setupReference, type AllianceSlot } from "./configureCall";
import { connection, scanConfigure } from "./configureScan";
import { defaultDestinations, type CodeDestinations } from "./destinations";
import { ownFileDestinations } from "../../test/destinations";

const { java, python: pythonHomes, cpp: cppHomes } = ownFileDestinations();
/** The homes of a language with the config in a whole file at `path`, declaring `scope`. */
const setupAt = (homes: CodeDestinations, path: string, scope?: string): CodeDestinations =>
  ({ homes: { ...homes.homes, setup: { path, kind: "file", ...(scope ? { scope } : {}) } } });

describe("the call a team copies", () => {
  it("is Java's Tempo.configure with method references, the setup file's config and the subsystem", () => {
    expect(configureSnippet("java", "2026", java).text).toBe([
      "import com.tempo.Tempo;",
      "import frc.robot.TempoSetup;",
      "",
      "Tempo.configure(",
      "    this::getPose,",
      "    this::resetPose,",
      "    this::getRobotRelativeSpeeds,",
      "    this::driveRobotRelative,",
      "    TempoSetup.CONFIG,",
      "    this);",
      "",
    ].join("\n"));
    expect(configureSnippet("java", "2027", java).text).toBe(configureSnippet("java", "2026", java).text);
  });

  it("is Python's Tempo.configure with bound methods, one argument per line, and the import of the setup module", () => {
    expect(configureSnippet("python", "2026", pythonHomes).text).toBe([
      "from tempo import Tempo",
      "import tempo_setup",
      "",
      "Tempo.configure(",
      "    self.get_pose,",
      "    self.reset_pose,",
      "    self.get_robot_relative_speeds,",
      "    self.drive_robot_relative,",
      "    tempo_setup.CONFIG,",
      "    self)",
      "",
    ].join("\n"));
    expect(configureSnippet("python", "2026", setupAt(pythonHomes, "team/config/robot_setup.py")).imports)
      .toBe("from tempo import Tempo\nfrom team.config import robot_setup");
  });

  it.each([["2026", "frc::Pose2d", "frc::ChassisSpeeds"], ["2027", "wpi::math::Pose2d", "wpi::math::ChassisVelocities"]] as const)
  ("is C++'s tempo::wpi::configure with four [this] lambdas in WPILib %s types", (year, pose, speeds) => {
    expect(configureSnippet("cpp", year, cppHomes).text).toBe([
      "#include <tempo/wpi/Setlist.h>",
      '#include "TempoSetup.h"',
      "",
      "tempo::wpi::configure(",
      "    [this] { return GetPose(); },",
      `    [this](const ${pose}& pose) { ResetPose(pose); },`,
      "    [this] { return GetRobotRelativeSpeeds(); },",
      `    [this](const ${speeds}& speeds) { DriveRobotRelative(speeds); },`,
      "    TempoSetup::kConfig,",
      "    {this});",
      "",
    ].join("\n"));
    expect(configureSnippet("cpp", year, setupAt(cppHomes, "RobotSetup.h", "team.config")).call)
      .toContain("    team::config::RobotSetup::kConfig,");
  });

  it.each([["java", "CONFIG", "//"], ["python", "CONFIG", "#"], ["cpp", "kConfig", "//"]] as const)
  ("names a %s config that has no file by its bare member, under one line that says where it is", (lang, member, mark) => {
    const snippet = configureSnippet(lang, "2026", defaultDestinations()[lang]);
    expect(snippet.placeholder).toBe(true);
    expect(snippet.call).toContain(`\n    ${member},\n`);
    expect(snippet.call.split("\n")[0]).toBe(`${mark} ${member} is in the Robot config code.`);
    expect(snippet.imports).not.toMatch(/Setup|setup/);
    const reference = setupReference(lang, defaultDestinations()[lang]);
    expect(reference).toMatchObject({ expression: member, imports: "", placeholder: true });
    expect(reference.matches.test(lang === "cpp" ? `Constants::${member}` : `Constants.${member}`)).toBe(true);
  });
});

describe("configure calls found in robot code", () => {
  const setup = setupReference("java", java);

  it("accepts any drivetrain arguments and reads only the config argument", () => {
    const source = `package frc.robot.subsystems;
public class Drive extends SubsystemBase {
  public Drive() {
    // Tempo.configure(a, b, c, d, old(), this);
    Tempo.configure(
        RobotState.getInstance()::getEstimatedPose,
        pose -> RobotState.getInstance().resetPose(pose),
        () -> kinematics.toChassisSpeeds(getModuleStates()),
        (speeds) -> { runVelocity(speeds); },
        TempoSetup.CONFIG,
        this);
  }
}
`;
    expect(configureCalls(source, "java", setup)).toMatchObject([{ line: 5, config: { kind: "gui" } }]);
  });

  it.each([
    ["an inline config", "new TempoConfig().withMass(54).withFrame(0.66, 0.66)", { kind: "inline" }],
    ["another value", "Constants.TEMPO_CONFIG", { kind: "other", written: "Constants.TEMPO_CONFIG" }],
    ["a qualified setup class", "frc.robot.TempoSetup.CONFIG", { kind: "gui" }],
    ["another class's CONFIG", "MySetup.CONFIG", { kind: "other", written: "MySetup.CONFIG" }],
  ] as const)("tells %s from Tempo's config", (_name, argument, config) => {
    const withSubsystem = `Tempo.configure(this::getPose, this::resetPose, this::getSpeeds, this::drive, ${argument}, this);`;
    const without = `Tempo.configure(this::getPose, this::resetPose, this::getSpeeds, this::drive,\n    ${argument});`;
    expect(configureCalls(withSubsystem, "java", setup)[0].config).toEqual(config);
    expect(configureCalls(without, "java", setup)[0].config).toEqual(config);
    expect(configureCalls(`Tempo.configure(${argument});`, "java", setup)[0].config).toEqual(config);
  });

  it("reads Python and C++ calls the same way", () => {
    const python = "class Drive:\n    def __init__(self):\n        Tempo.configure(lambda: state.pose, state.reset, lambda: self.speeds(), self.drive,\n            tempo_setup.CONFIG, self)\n";
    expect(configureCalls(python, "python", setupReference("python", pythonHomes))).toMatchObject([{ line: 3, config: { kind: "gui" } }]);
    const cpp = "Drive::Drive() {\n  tempo::wpi::configure([this] { return GetPose(); }, [this](auto pose) { Reset(pose); },\n      [this] { return Speeds(); }, [this](auto speeds) { Run(speeds); }, tempo::TempoConfig{}.with_mass(54), {this});\n}\n";
    expect(configureCalls(cpp, "cpp", setupReference("cpp", cppHomes))).toMatchObject([{ line: 2, config: { kind: "inline" } }]);
    const pythonInline = "Tempo.configure(a, b, c, d, TempoConfig().with_mass(54), self)\n";
    expect(configureCalls(pythonInline, "python", setupReference("python", pythonHomes))).toMatchObject([{ config: { kind: "inline" } }]);
    // the adapter's own configure(requirements, ...) binds a drivetrain without a config and is not the call.
    expect(configureCalls("tempo::wpi::Setlist::configure({this}, pose, reset, run);", "cpp", setupReference("cpp", cppHomes))).toEqual([]);
  });

  it("rewrites a file's one call to pass Tempo's config, keeping its drivetrain arguments", () => {
    const source = "  Drive() {\n    Tempo.configure(\n        this::readPose,\n        this::zero,\n        this::speeds,\n        this::run,\n        new TempoConfig()\n            .withMass(54)\n            .withFrame(0.66, 0.66),\n        this);\n  }\n";
    expect(callWithSetup(source, "java", setup)).toBe("Tempo.configure(\n    this::readPose,\n    this::zero,\n    this::speeds,\n    this::run,\n    TempoSetup.CONFIG,\n    this);");
    expect(callWithSetup("class A {}", "java", setup)).toBeNull();
  });
});

describe("the project scan", () => {
  const files: Record<string, string> = {
    "frc/robot/TempoSetup.java": "class TempoSetup { /* Tempo.configure(a, b, c, d, x, this); */ static void old() { Tempo.configure(a, b, c, d, x(), this); } }",
    "frc/robot/Robot.java": "class Robot { void configure() {} }",
    "frc/robot/subsystems/Drive.java": "class Drive {\n  Drive() {\n    Tempo.configure(this::a, this::b, this::c, this::d, TempoSetup.CONFIG, this);\n  }\n}\n",
    "frc/robot/sim/SimDrive.java": "class SimDrive {\n  SimDrive() { Tempo.configure(this::a, this::b, this::c, this::d, simConfig(), this); }\n}\n",
  };
  const reader = { list: async () => Object.keys(files), read: async (_root: string, path: string) => files[path] };

  it("names each call's file and line, skips the setup file, and prefers a call that passes Tempo's config", async () => {
    const facts = await scanConfigure("/robot/src/main/java", "java", java, reader);
    expect(facts.calls.map((call) => [call.path, call.line, call.config.kind])).toEqual([
      ["frc/robot/subsystems/Drive.java", 3, "gui"], ["frc/robot/sim/SimDrive.java", 2, "other"]]);
    expect(connection(facts)).toMatchObject({ state: "connected", call: { file: "Drive.java", line: 3 } });
    const only = await scanConfigure("/robot/src/main/java", "java", java, reader, ["frc/robot/sim/SimDrive.java"]);
    expect(connection(only)).toMatchObject({ state: "other", passes: "simConfig()", call: { file: "SimDrive.java" } });
    expect(connection({ root: "/robot", calls: [], marked: [] })).toEqual({ state: "missing" });
    expect(connection(null)).toEqual({ state: "missing" });
  });
});

describe("the alliance argument of a configure call", () => {
  const references = { java: setupReference("java", java), python: setupReference("python", pythonHomes), cpp: setupReference("cpp", cppHomes) };
  const heads = {
    java: "Tempo.configure(this::pose, this::reset, this::speeds, this::drive, TempoSetup.CONFIG",
    python: "Tempo.configure(self.pose, self.reset, self.speeds, self.drive, tempo_setup.CONFIG",
    cpp: "tempo::wpi::configure(pose, reset, speeds, drive, TempoSetup::kConfig",
  } as const;
  const slot = (lang: keyof typeof heads, rest: string, around = ""): AllianceSlot =>
    configureCalls(`${around}\n${heads[lang]}${rest});\n`, lang, references[lang])[0].alliance;
  const check = (code: string) => expect.objectContaining({ kind: "check", code });

  it.each([
    ["java", ", AllianceFlipUtil::shouldFlip, this", check("AllianceFlipUtil::shouldFlip")],
    ["java", ", AllianceFlipUtil::shouldFlip", check("AllianceFlipUtil::shouldFlip")],
    ["java", ", this", { kind: "none" }],
    ["java", "", { kind: "none" }],
    ["java", ", () -> true", check("() -> true")],
    ["java", ", () -> DriverStation.getAlliance().get() == Alliance.Red, this", check("() -> DriverStation.getAlliance().get() == Alliance.Red")],
    ["java", ", this::isRed, this", check("this::isRed")],
    ["python", ", AllianceFlipUtil.should_flip, self", check("AllianceFlipUtil.should_flip")],
    ["python", ", AllianceFlipUtil.should_flip", check("AllianceFlipUtil.should_flip")],
    ["python", ", self", { kind: "none" }],
    ["python", ", lambda: True", check("lambda: True")],
    ["python", ", lambda: True, self", check("lambda: True")],
    ["python", ", is_red_alliance=lambda: True, drive_subsystem=self", check("lambda: True")],
    ["python", ", drive_subsystem=self", { kind: "none" }],
    ["python", ", self,\n", { kind: "none" }],
    ["cpp", ", {this}", { kind: "none" }],
    ["cpp", ", {}", { kind: "none" }],
    ["cpp", ", AllianceFlipUtil::ShouldFlip, {this}", check("AllianceFlipUtil::ShouldFlip")],
    ["cpp", ", AllianceFlipUtil::ShouldFlip", check("AllianceFlipUtil::ShouldFlip")],
    ["cpp", ", [] { return true; }", check("[] { return true; }")],
    ["cpp", ", [this] { return IsRed(); }, {this}", check("[this] { return IsRed(); }")],
  ] as const)("reads %s%s", (lang, rest, expected) => expect(slot(lang, rest)).toEqual(expected));

  it("reads a name by what the file declares it to be", () => {
    expect(slot("java", ", drive", "class A { private final SwerveDrive drive; }")).toEqual({ kind: "none" });
    expect(slot("java", ", isRed", "class A { private final BooleanSupplier isRed = () -> true; }")).toEqual(check("isRed"));
    expect(slot("java", ", inherited", "class A extends B {}")).toMatchObject({ kind: "unclear", written: "inherited" });
    expect(slot("python", ", self.is_red", "class A:\n    def is_red(self):\n        return True\n")).toEqual(check("self.is_red"));
    expect(slot("python", ", self.swerve", "class A:\n    def __init__(self):\n        self.swerve = Swerve()\n")).toEqual({ kind: "none" });
    expect(slot("python", ", drive", "class A:\n    def __init__(self, drive: Swerve):\n        pass\n")).toEqual({ kind: "none" });
    expect(slot("python", ", flip", "class A:\n    def __init__(self, flip: Callable[[], bool]):\n        pass\n")).toMatchObject({ kind: "unclear" });
    expect(slot("python", ", container.part")).toMatchObject({ kind: "unclear" });
    expect(slot("cpp", ", IsRed", "bool IsRed() { return true; }")).toEqual(check("IsRed"));
    expect(slot("cpp", ", needs", "wpilib::commands::Requirements needs;")).toEqual({ kind: "none" });
    expect(slot("cpp", ", unknown")).toMatchObject({ kind: "unclear" });
  });

  it("reads a multi-line, commented call", () => {
    const source = "Tempo.configure(\n    a, // pose\n    b,\n    c,\n    d,\n    TempoSetup.CONFIG, /* config */\n    // the check\n    () -> {\n      return true;\n    }, // red\n    this);\n";
    expect(configureCalls(source, "java", references.java)[0].alliance).toEqual(check("() -> {\n  return true;\n}"));
  });

  it("takes the config-only form's second argument as the check", () => {
    expect(configureCalls("Tempo.configure(TempoSetup.CONFIG, () -> true);", "java", references.java)[0]).toMatchObject({ config: { kind: "gui" }, alliance: check("() -> true") });
    expect(configureCalls("Tempo.configure(tempo_setup.CONFIG, lambda: True)", "python", references.python)[0]).toMatchObject({ config: { kind: "gui" }, alliance: check("lambda: True") });
    expect(configureCalls("Tempo.configure(TempoSetup.CONFIG);", "java", references.java)[0].alliance).toEqual({ kind: "none" });
  });

  it("is in the copied call, with its import", () => {
    const snippet = configureSnippet("java", "2026", java, undefined, { code: "AllianceFlipUtil::shouldFlip", imports: ["import frc.robot.util.AllianceFlipUtil;"] });
    expect(snippet.call).toContain("    TempoSetup.CONFIG,\n    AllianceFlipUtil::shouldFlip,\n    this);");
    expect(snippet.imports).toContain("import frc.robot.util.AllianceFlipUtil;");
    expect(configureSnippet("python", "2026", pythonHomes, undefined, { code: "lambda: True", imports: [] }).call).toContain("    lambda: True,\n    self)");
    expect(configureSnippet("cpp", "2026", cppHomes, undefined, { code: "[] { return true; }", imports: [] }).call).toContain("    [] { return true; },\n    {this});");
    expect(configureSnippet("java", "2026", java, undefined, { code: "() -> true // sim", imports: [] }).call).toContain("    () -> true // sim\n    ,\n    this);");
  });

  it("gives no check to copy while its code can't be written", () => {
    expect(allianceCheck({ isRedAlliance: "isRed(" }, "java")).toBeUndefined();
    expect(allianceCheck({ isRedAlliance: "F::red", isRedAllianceWithheld: true }, "java")).toBeUndefined();
    expect(allianceCheck({ isRedAlliance: "  " }, "java")).toBeUndefined();
    expect(isRedAllianceIssue({ isRedAlliance: "isRed(" }, "java")).toBe("Is red alliance has unmatched brackets.");
    expect(isRedAllianceIssue({ isRedAlliance: '() -> "[".equals(mode) /* ( */' }, "java")).toBeNull();
    for (const code of ["F::red, this", "F::red; evil()", "// only a comment"]) {
      expect(isRedAllianceIssue({ isRedAlliance: code }, "java")).toBe("Is red alliance must be one expression.");
    }
    expect(isRedAllianceIssue({ isRedAlliance: "[a, b] { return a; }" }, "cpp")).toBeNull();
    expect(isRedAllianceIssue({ isRedAlliance: "() -> { int a = 1; return a > 0; }" }, "java")).toBeNull();
  });

  it("reads the imports the check's names need", () => {
    const source = "import frc.robot.util.AllianceFlipUtil;\nimport frc.robot.Constants;\nimport edu.wpi.first.wpilibj.*;\nimport com.tempo.*;\n";
    expect(importsFor("AllianceFlipUtil::shouldFlip", source, "java")).toEqual(["import frc.robot.util.AllianceFlipUtil;", "import edu.wpi.first.wpilibj.*;"]);
    expect(importsFor("Flip.red", "from util.flip import (\n    Flip,\n)\nfrom constants import Constants\nfrom tempo import Tempo\n", "python")).toEqual(["from util.flip import (\n    Flip,\n)"]);
    expect(importsFor("util::ShouldFlip", '#include "util/AllianceFlipUtil.h"\n#include <frc/DriverStation.h>\n#include <tempo/Tempo.h>\n', "cpp")).toEqual(['#include "util/AllianceFlipUtil.h"']);
  });
});
