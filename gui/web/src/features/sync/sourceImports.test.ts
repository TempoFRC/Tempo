import { describe, expect, it } from "vitest";
import { adaptBlockSections, adaptSyncImports, declaresName, plainBlockNames, usesName } from "./sourceImports";
import { initializeManagedSource, type ManagedSection } from "./managedSource";

const autos = (body: string, imports = "import com.tempo.*;"): ManagedSection[] => [
  { id: "autos-imports", text: imports }, { id: "autos", text: body },
];
const config = (body: string, imports = "import com.tempo.config.*;"): ManagedSection[] => [
  { id: "config-imports", text: imports }, { id: "config", text: body },
];

describe("Java sync import adaptation", () => {
  it("drops a generated WPILib Pose2d import the file already makes", () => {
    const source = "import edu.wpi.first.math.geometry.Pose2d;\nclass Autos {}\n";
    const body = "Composer route = Composer.startAt(new Pose2d(1, 2, new Rotation2d(0)));";
    const result = adaptSyncImports(source, "java", autos(body, "import com.tempo.*;\nimport edu.wpi.first.math.geometry.Pose2d;"));
    expect(result[1].text).toBe(body);
    expect(result[0].text).toBe("import com.tempo.*;");
    expect(source).toBe("import edu.wpi.first.math.geometry.Pose2d;\nclass Autos {}\n");
  });

  it("qualifies the generated WPILib Pose2d beside a handwritten Pose2d import", () => {
    const result = adaptSyncImports("import robot.Pose2d;\nclass Autos {}\n", "java",
      autos("Composer route = Composer.startAt(new Pose2d(1, 2, new Rotation2d(0)));", "import com.tempo.*;\nimport edu.wpi.first.math.geometry.Pose2d;"));
    expect(result[1].text).toBe("Composer route = Composer.startAt(new edu.wpi.first.math.geometry.Pose2d(1, 2, new Rotation2d(0)));");
    expect(result[0].text).toBe("import com.tempo.*;");
  });

  it("qualifies nested enum collisions", () => {
    const result = adaptSyncImports("import edu.wpi.first.wpilibj.DriverStation.Alliance;", "java",
      autos("Composer route = Composer.startAt(new Pose2d(1, 2, new Rotation2d(0))).originAlliance(Alliance.BLUE);"));
    expect(result[1].text).toContain(".originAlliance(com.tempo.Alliance.BLUE)");
    expect(result[1].text).toContain("new Pose2d(1, 2, new Rotation2d(0))");
  });

  it("removes conflicting generated explicit imports and qualifies their references", () => {
    const result = adaptSyncImports("import custom.Rotation2d;\nimport custom.Command;", "java", autos(
      "Command active = route.command();\nnew Rotation2d(0);",
      "import com.tempo.*;\nimport edu.wpi.first.math.geometry.Rotation2d;\nimport edu.wpi.first.wpilibj2.command.Command;",
    ));
    expect(result[0].text).toBe("import com.tempo.*;");
    expect(result[1].text).toBe("edu.wpi.first.wpilibj2.command.Command active = route.command();\nnew edu.wpi.first.math.geometry.Rotation2d(0);");
  });

  it("uses the generated import's WPILib year", () => {
    const result = adaptSyncImports("import custom.Command;", "java", autos("Command active = route.command();", "import org.wpilib.command2.Command;"));
    expect(result[0].text).toBe("");
    expect(result[1].text).toBe("org.wpilib.command2.Command active = route.command();");
  });

  it("handles configuration classes and an explicitly imported corner type", () => {
    const result = adaptSyncImports("import robot.SwerveModules;\nimport robot.Corner;\nimport robot.BumperConfigs;", "java", config(
      "SwerveModules.SDS.MK5i();\nnew BumperConfigs().roundCorner(Corner.FRONT_LEFT, 0.1);",
      "import com.tempo.config.*;\nimport com.tempo.config.Corner;\nimport com.tempo.config.BumperConfigs;",
    ));
    expect(result[0].text).toBe("import com.tempo.config.*;");
    expect(result[1].text).toBe("com.tempo.config.SwerveModules.SDS.MK5i();\nnew com.tempo.config.BumperConfigs().roundCorner(com.tempo.config.Corner.FRONT_LEFT, 0.1);");
  });

  it("keeps explicit imports authoritative over generated wildcard imports", () => {
    const result = adaptSyncImports("import robot.Setlist;", "java", autos("Setlist routine = Setlist.named(\"Routine\");", "import com.tempo.*;\nimport com.tempo.wpi.Setlist;"));
    expect(result[1].text).toBe('com.tempo.wpi.Setlist routine = com.tempo.wpi.Setlist.named("Routine");');
  });

  it("qualifies units imported from a static wildcard when an explicit name collides", () => {
    const result = adaptSyncImports("import static robot.Units.Seconds;", "java", autos(
      "route.giveUpAfter(Seconds.of(2));", "import com.tempo.*;\nimport static org.wpilib.units.Units.*;",
    ));
    expect(result[1].text).toBe("route.giveUpAfter(org.wpilib.units.Units.Seconds.of(2));");
  });

  it("does not modify matching or unrelated explicit imports", () => {
    const sections = autos("new Bias(1, 2, 0);", "import com.tempo.*;");
    expect(adaptSyncImports("import com.tempo.Bias;\nimport java.util.Map;", "java", sections)).toBe(sections);
  });

  it("leaves strings, comments, method references and already-qualified names intact", () => {
    const body = [
      'String label = "Bias";',
      "// Bias in a comment",
      "/* Bias */ new Bias(1, 2, 0);",
      "new com.tempo.Bias(1, 2, 0);",
      "drive.Bias();",
      "this::Bias;",
      'String text = """',
      "Bias",
      '""";',
    ].join("\n");
    const result = adaptSyncImports("import robot.Bias;", "java", autos(body));
    expect(result[1].text).toBe(body.replace("/* Bias */ new Bias", "/* Bias */ new com.tempo.Bias"));
  });

  it("ignores import text in handwritten strings and comments", () => {
    const sections = autos("new Bias(1, 2, 0);");
    const source = '// import robot.Bias;\n/* import robot.Bias; */\nString text = "import robot.Bias;";';
    expect(adaptSyncImports(source, "java", sections)).toBe(sections);
  });

  it("excludes current managed regions when collecting handwritten imports", () => {
    const existing = initializeManagedSource("", "java", [
      { id: "autos-imports", text: "import old.Bias;", line: 0 }, { id: "autos", text: "old source", line: 0 },
    ]);
    const sections = autos("new Bias(1, 2, 0);");
    expect(adaptSyncImports(existing.contents, "java", sections)).toBe(sections);
  });

  it("respects imports owned by the other synced destination", () => {
    const existing = initializeManagedSource("", "java", [
      { id: "config-imports", text: "import robot.Bias;", line: 0 }, { id: "config", text: "setup();", line: 0 },
    ]);
    expect(adaptSyncImports(existing.contents, "java", autos("new Bias(1, 2, 0);"))[1].text).toBe("new com.tempo.Bias(1, 2, 0);");
  });

  it("is idempotent without mutating the input sections", () => {
    const sections = autos("new Bias(1, 2, 0);");
    const next = adaptSyncImports("import robot.Bias;", "java", sections);
    expect(adaptSyncImports("import robot.Bias;", "java", next)).toEqual(next);
    expect(sections[1].text).toBe("new Bias(1, 2, 0);");
  });

  it("handles comments and spacing within import declarations", () => {
    const result = adaptSyncImports("import /* type */ robot . Bias;", "java", autos("new Bias(1, 2, 0);"));
    expect(result[1].text).toBe("new com.tempo.Bias(1, 2, 0);");
  });

  it("rejects an unresolved generated type collision instead of choosing a package", () => {
    expect(() => adaptSyncImports("import robot.FutureType;", "java", autos("new FutureType();"))).toThrow('Import "robot.FutureType" conflicts');
  });

  it("qualifies collisions from an explicit import of a previously unknown type", () => {
    const result = adaptSyncImports("import robot.FutureType;", "java", autos("new FutureType();", "import com.tempo.FutureType;"));
    expect(result[1].text).toBe("new com.tempo.FutureType();");
  });

  it("leaves out a generated type nothing names, and keeps one the file's own code names", () => {
    const imports = "import com.tempo.*;\nimport com.tempo.wpi.Setlist;\nimport edu.wpi.first.math.geometry.Translation2d;\nimport java.util.List;";
    const body = "Composer route = Composer.startAt(new Pose2d(1, 2, new Rotation2d(0)));";
    expect(adaptSyncImports("class Autos {}\n", "java", autos(body, imports))[0].text).toBe("import com.tempo.*;");
    const team = "class Autos {\n  List<Translation2d> points;\n}\n";
    expect(adaptSyncImports(team, "java", autos(body, imports))[0].text)
      .toBe("import com.tempo.*;\nimport edu.wpi.first.math.geometry.Translation2d;\nimport java.util.List;");
  });

  it.each(["python", "cpp"] as const)("leaves %s imports unchanged", (language) => {
    const sections = autos("new Bias(1, 2, 0);");
    expect(adaptSyncImports("import robot.Bias;", language, sections)).toBe(sections);
  });
});

describe("names a team file takes for itself", () => {
  it("qualifies a generated type the file declares as a nested class", () => {
    const source = "class RobotContainer {\n  static class Pose2d {\n  }\n}\n";
    const result = adaptSyncImports(source, "java", autos("Composer route = Composer.startAt(new Pose2d(1, 2, new Rotation2d(0)));",
      "import com.tempo.*;\nimport edu.wpi.first.math.geometry.Pose2d;\nimport edu.wpi.first.math.geometry.Rotation2d;"));
    expect(result[1].text).toBe("Composer route = Composer.startAt(new edu.wpi.first.math.geometry.Pose2d(1, 2, new Rotation2d(0)));");
    expect(result[0].text).toBe("import com.tempo.*;\nimport edu.wpi.first.math.geometry.Rotation2d;");
  });

  const javaConfig = config("public static final TempoConfig CONFIG = new TempoConfig()\n    .withModule(SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, DCMotor.getKrakenX60Foc(1), Amps.of(80)))\n    .withModuleOffsets(new Translation2d(0.279, 0.279))\n    .withMass(Kilograms.of(54))\n    .withBumpers(new BumperConfigs().roundCorner(Corner.FRONT_LEFT, 0.1));",
    "import com.tempo.config.*;\nimport com.tempo.config.Corner;\nimport com.tempo.config.BumperConfigs;\nimport edu.wpi.first.math.geometry.Translation2d;\nimport edu.wpi.first.math.system.plant.DCMotor;\nimport static edu.wpi.first.units.Units.*;");

  it("writes every Java name the file uses in full, and reads the block back in the short names", () => {
    const outside = "package team;\nimport team.geometry.*;\nclass Constants {\n  Translation2d a; DCMotor b; TempoConfig c; SwerveModules d; BumperConfigs e; Corner f;\n  double Amps, Kilograms;\n}\n";
    const [imports, body] = adaptBlockSections(outside, "java", javaConfig);
    expect(imports.text).toBe("import com.tempo.config.*;\nimport static edu.wpi.first.units.Units.*;");
    expect(body.text).toContain("public static final com.tempo.config.TempoConfig CONFIG = new com.tempo.config.TempoConfig()");
    expect(body.text).toContain(".withModule(com.tempo.config.SwerveModules.SDS.MK4i(com.tempo.config.SwerveModules.SdsMk4iGear.L3, edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1), edu.wpi.first.units.Units.Amps.of(80)))");
    expect(body.text).toContain(".withModuleOffsets(new edu.wpi.first.math.geometry.Translation2d(0.279, 0.279))");
    expect(body.text).toContain(".withMass(edu.wpi.first.units.Units.Kilograms.of(54))");
    expect(body.text).toContain(".withBumpers(new com.tempo.config.BumperConfigs().roundCorner(com.tempo.config.Corner.FRONT_LEFT, 0.1));");
    expect(plainBlockNames(body.text, "java")).toBe(javaConfig[1].text);
    // 2027 names read back the same way.
    expect(plainBlockNames("new org.wpilib.math.geometry.Translation2d(1, 2); org.wpilib.units.Units.Meters.of(1); org.wpilib.math.system.DCMotor.getNEO(1);", "java"))
      .toBe("new Translation2d(1, 2); Meters.of(1); DCMotor.getNEO(1);");
    expect(plainBlockNames("org.wpilib.math.system.DCMotor.getNeo(1);", "java")).toBe("DCMotor.getNeo(1);");
  });

  it("leaves Java sections as they are in a file that uses none of the names, and drops an import the file makes", () => {
    const [imports, body] = adaptBlockSections("import edu.wpi.first.math.geometry.Translation2d;\nclass Constants {\n  Translation2d origin;\n}\n", "java", javaConfig);
    expect(body.text).toBe(javaConfig[1].text);
    expect(imports.text).toBe(javaConfig[0].text.replace("import edu.wpi.first.math.geometry.Translation2d;\n", ""));
  });

  it("keeps a name's short form and import where Tempo's imports already give the file's own code that meaning", () => {
    const sections = config("HUB = new Pose2d(1, 2, new Rotation2d(0));", "import edu.wpi.first.math.geometry.Pose2d;\nimport edu.wpi.first.math.geometry.Rotation2d;");
    const outside = "class RobotContainer {\n  Pose2d start() { return new Pose2d(); }\n}\n";
    expect(adaptBlockSections(outside, "java", sections)[1].text).toContain("new edu.wpi.first.math.geometry.Pose2d(1, 2");
    const held = adaptBlockSections(outside, "java", sections, "import edu.wpi.first.math.geometry.Pose2d;");
    expect(held).toEqual(sections);
    // a name the file's own code imports or declares otherwise keeps its own meaning there.
    expect(adaptBlockSections(`import team.Pose2d;\n${outside}`, "java", sections, "import edu.wpi.first.math.geometry.Pose2d;")[1].text)
      .toContain("new edu.wpi.first.math.geometry.Pose2d(1, 2");
    const python: ManagedSection[] = [{ id: "poses-imports", text: "from wpimath.geometry import Pose2d" }, { id: "poses", text: "HUB = Pose2d(1, 2)" }];
    expect(adaptBlockSections("def start():\n    return Pose2d()\n", "python", python, "from wpimath.geometry import Pose2d")).toEqual(python);
    expect(adaptBlockSections("from team import Pose2d\n", "python", python, "from wpimath.geometry import Pose2d")[0].text)
      .toBe("from wpimath.geometry import Pose2d as _tempo_Pose2d");
  });

  it.each([
    ["a field", "  private final double Rotation2d = 0;"],
    ["a parameter", "  void turn(Rotation2d heading, double Rotation2d) {}"],
    ["a local", "  void turn() { var Rotation2d = 1; }"],
    ["a loop variable", "  void turn(double[] all) { for (double Rotation2d : all) {} }"],
  ])("writes a name in full where Tempo's imports give it but the Java file declares %s of that name", (_name, member) => {
    const sections = config("HUB = new Pose2d(1, 2, Rotation2d.fromDegrees(0));", "import edu.wpi.first.math.geometry.Rotation2d;");
    const held = "import edu.wpi.first.math.geometry.Rotation2d;";
    expect(adaptBlockSections(`class RobotContainer {\n${member}\n}\n`, "java", sections, held)[1].text)
      .toBe("HUB = new Pose2d(1, 2, edu.wpi.first.math.geometry.Rotation2d.fromDegrees(0));");
    // a use of the type is no declaration of the name.
    expect(adaptBlockSections("class RobotContainer {\n  Object start() { return new Rotation2d(0); }\n}\n", "java", sections, held)).toEqual(sections);
  });

  it.each([
    ["an assignment", "Rotation2d = None"], ["an annotated assignment", "Rotation2d: object = None"], ["a tuple assignment", "x, Rotation2d = 1, 2"],
    ["a function", "def Rotation2d():\n    pass"], ["a class", "class Rotation2d:\n    pass"], ["a parameter", "def turn(self, Rotation2d):\n    pass"],
    ["a loop variable", "for Rotation2d in []:\n    pass"], ["a with target", "with open('f') as Rotation2d:\n    pass"],
  ])("imports a name under an alias where Tempo's imports give it but the Python module binds it with %s", (_name, binding) => {
    const sections: ManagedSection[] = [{ id: "poses-imports", text: "from wpimath.geometry import Rotation2d" }, { id: "poses", text: "HUB = Rotation2d.fromDegrees(0)" }];
    const [imports, body] = adaptBlockSections(`${binding}\n`, "python", sections, "from wpimath.geometry import Rotation2d");
    expect(imports.text).toBe("from wpimath.geometry import Rotation2d as _tempo_Rotation2d");
    expect(body.text).toBe("HUB = _tempo_Rotation2d.fromDegrees(0)");
    expect(adaptBlockSections("def turn():\n    return Rotation2d.fromDegrees(90)\n", "python", sections, "from wpimath.geometry import Rotation2d")).toEqual(sections);
  });

  it.each([
    ["java", "class C {\n  void turn(Rotation2d heading, double Rotation2d) {}\n}\n", true, true],
    ["java", "class C {\n  private final double Rotation2d = 0;\n}\n", true, false],
    ["java", "class C {\n  Object start() { return new Rotation2d(0); }\n}\n", false, true],
    ["python", "def reset(pose=Rotation2d()):\n    return pose\n", false, true],
    ["python", "turn = lambda heading=Rotation2d(): heading\n", false, true],
    ["python", "def turn(heading: Rotation2d, Rotation2d=None):\n    pass\n", true, true],
    ["python", "def turn(Rotation2d=None):\n    pass\n", true, false],
    ["python", "Rotation2d = None\n", true, false],
  ] as const)("tells a %s declaration of a name from a use of it in %j", (language, outside, declares, uses) => {
    expect(declaresName(outside, language, "Rotation2d")).toBe(declares);
    expect(usesName(outside, language, "Rotation2d")).toBe(uses);
  });

  it("aliases the Python names a module binds itself, except a name it imports the same way", () => {
    const sections: ManagedSection[] = [{ id: "config-imports", text: "from tempo import (\n    TempoConfig,\n    SwerveModules)\nfrom wpimath.system.plant import DCMotor" },
      { id: "config", text: "CONFIG = (TempoConfig()\n    .with_module(SwerveModules.SDS.MK4i(gear, DCMotor.krakenX60FOC(1), 60))  # DCMotor\n    .with_telemetry(other.DCMotor))" }];
    const [imports, body] = adaptBlockSections("from tempo import TempoConfig\nimport mylib as DCMotor\nx = TempoConfig\n", "python", sections);
    expect(imports.text).toBe("from tempo import (\n    TempoConfig,\n    SwerveModules)\nfrom wpimath.system.plant import DCMotor as _tempo_DCMotor");
    expect(body.text).toBe("CONFIG = (TempoConfig()\n    .with_module(SwerveModules.SDS.MK4i(gear, _tempo_DCMotor.krakenX60FOC(1), 60))  # DCMotor\n    .with_telemetry(other.DCMotor))");
    expect(plainBlockNames(body.text, "python")).toBe(sections[1].text);
    expect(adaptBlockSections("import commands2\n", "python", sections)).toBe(sections);
  });

  it.each([
    ["a nested namespace", "namespace robot { namespace tempo { int bpm; } }", true],
    ["a class", "struct tempo { int bpm; };", true],
    ["a variable", "class Music {\n  double tempo = 120;\n};", true],
    ["an alias", "using tempo = double;", true],
    ["a using directive", "using namespace tempo;\nclass Constants {};", false],
    ["its own qualified uses", "auto x = tempo::TempoConfig{};\n// int tempo;", false],
  ])("names the C++ namespace from the global one beside %s", (_name, outside, own) => {
    const sections: ManagedSection[] = [{ id: "config-imports", text: "#include <tempo/TempoConfig.h>" },
      { id: "config", text: "inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n    .with_mass(54);  // tempo::" }];
    const result = adaptBlockSections(outside, "cpp", sections);
    expect(result[1].text).toBe(own ? "inline const ::tempo::TempoConfig kConfig = ::tempo::TempoConfig{}\n    .with_mass(54);  // tempo::" : sections[1].text);
    expect(result[0].text).toBe(sections[0].text);
    expect(plainBlockNames(result[1].text, "cpp")).toBe(sections[1].text);
  });
});
