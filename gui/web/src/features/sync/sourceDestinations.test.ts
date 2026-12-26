import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { repoRoot } from "../../test/paths";
import { findSourceDestinations, initializeAtDestination, isAutosMemberRegion, isConfigDeclarationAtScope, validateAutosMemberNames } from "./sourceDestinations";
import { inspectManagedSource, type ManagedSection, type SourceLanguage } from "./managedSource";
import { convertManagedSource, inspectPlainSource, patchPlainSource } from "./plainSource";
import { prepareSyncSections } from "./syncSource";

function sections(kind: "autos" | "config", language: SourceLanguage): ManagedSection[] {
  return [{ id: `${kind}-imports`, text: language === "java" ? "import com.tempo.*;" : language === "cpp" ? "#include <tempo/Composer.h>" : "from tempo import *" },
    { id: kind, text: language === "python" ? "generated()" : "generated();" }];
}

function memberSections(name = "route"): ManagedSection[] {
  return [{ id: "autos-imports", text: "import com.tempo.Composer;" },
    { id: "autos", text: `Composer ${name} = Composer.startAt(new Pose2d(1, 2, 0));` }];
}

function configurationSections(language: SourceLanguage): ManagedSection[] {
  const declaration = language === "java" ? "private static final TempoConfig TEMPO_CONFIG = buildConfig();"
    : language === "python" ? "TEMPO_CONFIG = build_config()" : "static const auto kTempoConfig = BuildConfig();";
  const body = language === "java" ? "Tempo.configure(this::getPose, this::setPose, this::getSpeeds, this::runVelocity, TEMPO_CONFIG, this);"
    : language === "python" ? "Tempo.configure(self.get_pose, self.set_pose, self.get_speeds, self.run_velocity, self.TEMPO_CONFIG, self)"
    : "tempo::wpi::configure(\n    [this] { return this->GetPose(); },\n    [this](const tempo::wpilib::Pose2d& pose) { this->SetPose(pose); },\n    [this] { return this->GetSpeeds(); },\n    [this](const tempo::wpilib::ChassisSpeeds& speeds) { this->RunVelocity(speeds); },\n    kTempoConfig,\n    {this});";
  return [{ ...sections("config", language)[0] }, { id: "config-declaration", text: declaration }, { id: "config", text: body }];
}

describe("Java source destinations", () => {
  it.each([
    "public class TempoPaths", "class TempoPaths", "public final class TempoPaths",
    "@Deprecated\npublic class TempoPaths", '@Metadata(value = "Autonomous")\npublic class TempoPaths',
  ])("adds public route fields directly inside %s", (declaration) => {
    const source = `package frc.robot;\n\n${declaration} {\n}\n`;
    const [destination] = findSourceDestinations(source, "java", "autos");
    expect(destination).toMatchObject({ kind: "class", className: "TempoPaths", declarationScope: "class", indent: "    " });
    expect(destination.label).toContain("TempoPaths fields");
    expect(findSourceDestinations(source, "java", "config")).toEqual([]);
    const result = initializeAtDestination(source, "java", memberSections(), destination);
    const plain = convertManagedSource(result.contents, "java", ["autos-imports", "autos"], result.baseline);
    expect(plain.contents).toBe(`package frc.robot;\nimport com.tempo.Composer;\n\n${declaration} {\n    public final Composer route = Composer.startAt(new Pose2d(1, 2, 0));\n}\n`);
    const [created] = findSourceDestinations(plain.contents, "java", "autos");
    expect(created.kind).toBe("class");
    const generated = inspectPlainSource(plain.contents, "java", plain.slices).find((region) => region.id === "autos")!;
    expect(generated.start).toBeGreaterThan(created.bodyStart);
    expect(generated.end).toBeLessThanOrEqual(created.bodyEnd);
    expect(isAutosMemberRegion(plain.contents, "java", created, generated.start, generated.end)).toBe(true);
  });

  it.each(["class TempoPaths {}", "class TempoPaths { }", "class TempoPaths { /* Route definitions. */ }"])("initializes an inline empty class: %s", (source) => {
    const [destination] = findSourceDestinations(source, "java", "autos");
    const result = initializeAtDestination(source, "java", memberSections(), destination);
    const plain = convertManagedSource(result.contents, "java", ["autos-imports", "autos"], result.baseline);
    expect(plain.contents).toContain("    public final Composer route = Composer.startAt(new Pose2d(1, 2, 0));\n}");
    expect(plain.contents).not.toContain("TempoPaths()");
    expect(plain.contents).toContain(source.slice(0, source.lastIndexOf("}")));
    expect(plain.contents).not.toContain("tempo:");
  });

  it.each(["\n", "\r\n", "\r"])("preserves source text, imports, BOM and %j newlines while adding fields", (newline) => {
    const source = "\uFEFF" + ["/* Robot autonomous routes. */", "package frc.robot;", "import com.tempo.Composer;", "", "public class TempoPaths {",
      "\t// Route definitions.", "}", "// End of robot autos.", ""].join(newline);
    const rawSections = memberSections();
    const prepared = prepareSyncSections(source, "java", rawSections);
    const [destination] = findSourceDestinations(source, "java", "autos");
    const result = initializeAtDestination(source, "java", prepared, destination);
    const plain = convertManagedSource(result.contents, "java", ["autos-imports", "autos"], result.baseline);
    const field = `\tpublic final Composer route = Composer.startAt(new Pose2d(1, 2, 0));${newline}`;
    expect(plain.contents).toBe(source.replace(`${newline}}`, `${newline}${field}}`));
    expect(plain.contents.split("import com.tempo.Composer;")).toHaveLength(2);
    expect(plain.contents).not.toContain("tempo:");
    expect(plain.baseline.autos).toBe(field);
  });

  it("tracks subsequent field updates without replacing handwritten text", () => {
    const source = "package frc.robot;\n\npublic class TempoPaths {\n    // Route definitions.\n}\n";
    const initial = memberSections();
    const [destination] = findSourceDestinations(source, "java", "autos");
    const result = initializeAtDestination(source, "java", prepareSyncSections(source, "java", initial), destination);
    const plain = convertManagedSource(result.contents, "java", ["autos-imports", "autos"], result.baseline);
    const target = { slices: plain.slices };
    const edited = plain.contents.replace("// Route definitions.", "// Autonomous route definitions.");
    const next = initial.map((section) => ({ ...section, text: section.id === "autos"
      ? section.text.replace("Composer route", "public final Composer route").replace("Pose2d(1, 2, 0)", "Pose2d(3, 2, 0)") : section.text }));
    const update = (text: string, slices: typeof plain.slices) => patchPlainSource(text, "java", prepareSyncSections(text, "java", next, { slices }), slices);
    const updated = update(edited, target.slices);
    expect(updated.contents).toBe(edited.replace("Pose2d(1, 2, 0)", "Pose2d(3, 2, 0)"));
    expect(updated.contents).not.toContain("TempoPaths()");
    expect(updated.contents).not.toContain("tempo:");
    expect(update(updated.contents, updated.slices).contents).toBe(updated.contents);
  });

  it.each([
    "abstract class TempoPaths {}",
    "interface TempoPaths {}",
    "@interface TempoPaths {}",
    "enum TempoPaths {}",
    "record TempoPaths() {}",
  ])("does not offer fields in an unsupported class: %s", (source) => {
    expect(findSourceDestinations(source, "java", "autos").filter((destination) => destination.kind === "class")).toEqual([]);
  });

  it.each([
    "public class TempoPaths extends Parent {}",
    "class TempoPaths implements Runnable, Serializable {}",
    "public final class TempoPaths<T extends Comparable<T>> extends Base<T> implements Runnable {}",
    "public class TempoPaths\n    extends TimedRobot {}",
  ])("offers fields in a top-level class with type parameters or supertypes: %j", (source) => {
    expect(findSourceDestinations(source, "java", "autos").filter((destination) => destination.kind === "class").map((destination) => destination.className)).toEqual(["TempoPaths"]);
  });

  it.each(["class Outer { class TempoPaths {} }", "class Outer { static class TempoPaths {} }"])("excludes the nested class from field destinations: %s", (source) => {
    expect(findSourceDestinations(source, "java", "autos").filter((destination) => destination.kind === "class").map((destination) => destination.className)).toEqual(["Outer"]);
  });

  it.each(["\n", "\r\n"])("appends fields after handwritten declarations and methods with %j newlines", (newline) => {
    const source = ["package frc.robot;", "", "public class TempoPaths {",
      "    private final Command intake = makeIntake();", "    private final Runnable callback = () -> { record(\"};\"); };",
      "    public void register() { publish(); }", "    // Autonomous definitions.", "}", ""].join(newline);
    const destinations = findSourceDestinations(source, "java", "autos");
    const target = destinations.find((entry) => entry.kind === "class")!;
    expect(target.offset).toBe(source.lastIndexOf("}"));
    expect(target.indent).toBe("    ");
    expect(target.followingIndent).toBe("");
    expect(destinations.filter((entry) => entry.kind === "method").map((entry) => entry.className)).toEqual(["TempoPaths"]);
    const result = initializeAtDestination(source, "java", memberSections(), target);
    const plain = convertManagedSource(result.contents, "java", ["autos-imports", "autos"], result.baseline);
    expect(plain.contents.indexOf("public final Composer route")).toBeGreaterThan(plain.contents.indexOf("public void register()"));
    expect(plain.contents.replace(plain.baseline["autos-imports"]!, "").replace(plain.baseline.autos!, "")).toBe(source);
    const [region] = inspectPlainSource(plain.contents, "java", plain.slices).filter((entry) => entry.id === "autos");
    const current = findSourceDestinations(plain.contents, "java", "autos").find((entry) => entry.kind === "class")!;
    expect(isAutosMemberRegion(plain.contents, "java", current, region.start, region.end)).toBe(true);
  });

  it("distinguishes direct fields and empty insertion points from nested bodies and literals", () => {
    const source = "class Autos {\n    int count;\n    void build() {\n        generated();\n    }\n"
      + "    Runnable callback = () -> { nested(); };\n    String text = \"value\";\n    /* Example. */\n}\n";
    const target = findSourceDestinations(source, "java", "autos").find((entry) => entry.kind === "class")!;
    const member = source.indexOf("    int count;");
    expect(isAutosMemberRegion(source, "java", target, member, member + "    int count;\n".length)).toBe(true);
    expect(isAutosMemberRegion(source, "java", target, target.bodyStart, target.bodyStart)).toBe(true);
    expect(isAutosMemberRegion(source, "java", target, target.bodyEnd, target.bodyEnd)).toBe(true);
    for (const text of ["generated();", "nested();", "value", "Example."]) {
      const offset = source.indexOf(text);
      expect(isAutosMemberRegion(source, "java", target, offset, offset)).toBe(false);
      expect(isAutosMemberRegion(source, "java", target, offset, offset + text.length)).toBe(false);
    }
    expect(isAutosMemberRegion(source, "cpp", target, member, member)).toBe(false);
  });

  it.each([
    'private final String route = "label";',
    "int route;",
    "Object[] route = { one, two };",
    "int first, route;",
    "int first = 1, route = 2, last = 3;",
    "int[] first = {1}, route[] = {{2}};",
    "Map<String, List<Command>> route;",
    "Map<String, Command> first = new HashMap<String, Command>(), route = other;",
    "Runnable first = () -> { call(); }, route = () -> run();",
    "Object first = new Object() { int nested; }, route = value;",
    '@Metadata(value = { "label", "route" }) private final Object route = value;',
    "Object route @Metadata [] = value;",
    "boolean first = left < maximum, route = right > minimum;",
  ])("rejects an existing same-name field regardless of its declaration type: %s", (field) => {
    const source = `class Autos {\n    ${field}\n}\n`;
    const destination = findSourceDestinations(source, "java", "autos").find((entry) => entry.kind === "class")!;
    expect(() => initializeAtDestination(source, "java", memberSections(), destination))
      .toThrow("Auto fields already exist in the selected class: route.");
  });

  it.each([
    "void route() {}",
    "native void route();",
    "void build() { String route = label; }",
    "Autos() { String route = label; }",
    "class Nested { String route; }",
    "record Nested(String route) {}",
    "static { String route = label; }",
    "{ String route = label; }",
    "Runnable callback = () -> { String route = label; };",
    "Object factory = new Object() { String route; };",
    'String text = "Object route;"; // int route;',
    "Factory<A, route, C> factory = new Factory<A, route, C>();",
    "Factory<A, route, C> factory = Factory<A, route, C>::new;",
    "Factory factory = factory.<A, route, C>create();",
    "Factory factory = new Outer<A>().new Inner<B, route, C>();",
  ])("allows names that are not direct fields in the selected class: %s", (member) => {
    const source = `class Autos {\n    ${member}\n}\n`;
    const destination = findSourceDestinations(source, "java", "autos").find((entry) => entry.kind === "class")!;
    expect(() => initializeAtDestination(source, "java", memberSections(), destination)).not.toThrow();
  });

  it.each(["\n", "\r\n", "\r"])("reports every colliding field with %j newlines", (newline) => {
    const source = ["class Other { int route; }", "class Autos {", "    String enabled, group;", "    void route() {}", "}", ""].join(newline);
    const destination = findSourceDestinations(source, "java", "autos").find((entry) => entry.kind === "class" && entry.className === "Autos")!;
    const body = "public final Composer route = Composer.empty();\npublic final Composer enabled = Composer.empty();\n"
      + "public final Setlist group = Setlist.named(\"Group\").drive(enabled);";
    expect(() => validateAutosMemberNames(source, destination, body)).toThrow("selected class: enabled, group.");
    expect(() => validateAutosMemberNames(source, destination, "public final Composer route = Composer.empty();")).not.toThrow();
  });

  it("validates updates with the tracked fields blanked without changing source offsets", () => {
    const owned = "    public final Composer route = Composer.empty();";
    const source = `class Autos {\r\n    int handwritten;\r\n${owned}\r\n}\r\n`;
    const destination = findSourceDestinations(source, "java", "autos").find((entry) => entry.kind === "class")!;
    const outside = source.replace(owned, " ".repeat(owned.length));
    expect(() => validateAutosMemberNames(outside, destination, owned)).not.toThrow();
    expect(() => validateAutosMemberNames(outside, destination, "private final boolean handwritten = true;"))
      .toThrow("selected class: handwritten.");
    const methodSource = "class Autos { void build() {} }";
    const method = findSourceDestinations(methodSource, "java", "autos").find((entry) => entry.kind === "method")!;
    expect(() => validateAutosMemberNames(methodSource, method, owned)).toThrow("Auto fields require a Java class destination.");
  });

  it.each(["public TempoPaths() {}", "private TempoPaths(int count) {}", "void build() {}"])(
    "keeps the existing destination without adding a constructor: %s", (member) => {
      const source = `public class TempoPaths { ${member} }`;
      const destinations = findSourceDestinations(source, "java", "autos");
      expect(destinations).toHaveLength(2);
      expect(destinations[1].kind).toBe("class");
      const result = initializeAtDestination(source, "java", sections("autos", "java"), destinations[0]);
      expect(result.contents.match(/TempoPaths\(/g)?.length ?? 0).toBe(member.includes("TempoPaths(") ? 1 : 0);
    },
  );

  it("rejects a stale empty-class destination after a constructor is added", () => {
    const source = "public class TempoPaths {\n}\n";
    const [destination] = findSourceDestinations(source, "java", "autos");
    expect(() => initializeAtDestination(source.replace("\n}", "\n    public TempoPaths() {}\n}"), "java", sections("autos", "java"), destination))
      .toThrow("selected method changed");
  });

  it("finds named constructors, overloads and multiline methods", () => {
    const source = `package frc.robot;
class Drive {
  public Drive(
      Gyro gyro,
      Module first) {
    initialize();
  }
  private void configure() throws Exception {
    ready();
  }
  void configure(int mode) {}
  static void buildAutos() {}
}
`;
    const autos = findSourceDestinations(source, "java", "autos");
    expect(autos.map((entry) => entry.label)).toEqual([
      "Drive(Gyro gyro, Module first) · line 3", "Drive.configure() · line 8",
      "Drive.configure(int mode) · line 11", "Drive.buildAutos() · line 12", "Drive fields · line 2",
    ]);
    expect(autos.map((entry) => entry.kind)).toEqual(["constructor", "method", "method", "method", "class"]);
    expect(findSourceDestinations(source, "java", "config")).toHaveLength(1);
  });

  it("inserts autos at the start without changing existing lines", () => {
    const source = "package frc.robot;\nclass Autos {\n    void build() {\n        register();\n    }\n}\n";
    const [target] = findSourceDestinations(source, "java", "autos");
    const result = initializeAtDestination(source, "java", sections("autos", "java"), target);
    expect(result.contents).toContain("void build() {\n        // tempo:begin autos\n        generated();\n        // tempo:end autos\n        register();");
    expect(result.contents).toContain("package frc.robot;\n// tempo:begin autos-imports\n");
    expect(result.contents.endsWith("        register();\n    }\n}\n")).toBe(true);
  });

  it.each(["super(hardware);", "this(hardware);", "outer.super(hardware);", "<Hardware>super(hardware);"])("keeps %s before generated constructor code", (invocation) => {
    const source = `class Drive {\n  Drive() {\n    ${invocation} // constructor call\n    initialize();\n  }\n}\n`;
    const [target] = findSourceDestinations(source, "java", "autos");
    const { contents } = initializeAtDestination(source, "java", sections("autos", "java"), target);
    expect(contents).toContain(`${invocation} // constructor call\n    // tempo:begin autos`);
    expect(contents.indexOf("generated();")).toBeLessThan(contents.indexOf("initialize();"));
  });

  it("places configuration after hardware initialization and before a terminal return", () => {
    const source = "class Drive {\n  Drive() {\n    initialize();\n    return;\n  }\n}\n";
    const [target] = findSourceDestinations(source, "java", "config");
    const { contents } = initializeAtDestination(source, "java", sections("config", "java"), target);
    expect(contents).toContain("initialize();\n    // tempo:begin config\n    generated();\n    // tempo:end config\n    return;");
  });

  it.each(["if (disabled) return;", "if (disabled) { return; }", "return; initialize();", "if (disabled) return; return;", "throw new Exception();"])("excludes configuration with unsafe return flow: %s", (body) => {
    const source = `class Drive {\n  Drive() { ${body} }\n}\n`;
    expect(findSourceDestinations(source, "java", "config")).toEqual([]);
    expect(findSourceDestinations(source, "java", "autos")).toHaveLength(2);
  });

  it("skips fake declarations, local classes, lambdas and control blocks", () => {
    const source = `class Autos {
  String text = "void fake() {}";
  String multiline = """
      void otherFake() {}
      """;
  // void commented() {}
  /* void hidden() {} */
  Runnable field = () -> {};
  static { initialize(); }
  void build() {
    if (ready()) { run(); }
    Runnable local = () -> {};
    class Local { void hidden() {} }
  }
}
`;
    expect(findSourceDestinations(source, "java", "autos").map((entry) => entry.label)).toEqual(["Autos.build() · line 10", "Autos fields · line 1"]);
  });

  it.each(["while (true) {}", "while (1) {}", "for (;;) {}", "for (; true;) {}"])("does not append configuration after a constant loop: %s", (body) => {
    const source = `class Drive { Drive() { ${body} } }`;
    expect(findSourceDestinations(source, "java", "config")).toEqual([]);
    expect(findSourceDestinations(source, "cpp", "config")).toEqual([]);
  });

  it("handles annotations and nested named classes", () => {
    const source = "class Outer {\n  class Inner {\n    @Override\n    public void setup() {}\n  }\n}\n";
    expect(findSourceDestinations(source, "java", "autos")[0].label).toContain("Inner.setup()");
  });

  it.each(["class Drive { Drive() {} }", "class Drive { Drive() { initialize(); } }"])("supports inline bodies: %s", (source) => {
    const [target] = findSourceDestinations(source, "java", "config");
    const result = initializeAtDestination(source, "java", sections("config", "java"), target);
    expect(inspectManagedSource(result.contents, "java")).toHaveLength(2);
    expect(result.baseline.config).toBe("        generated();\n");
    expect(result.contents.indexOf("generated();")).toBeGreaterThan(result.contents.indexOf("initialize();"));
  });

  it("refuses unbalanced sources and non-method declarations", () => {
    expect(findSourceDestinations("class A { void build() {", "java", "autos")).toEqual([]);
    expect(findSourceDestinations("abstract class A { abstract void build(); }", "java", "autos")).toEqual([]);
    expect(findSourceDestinations("void freeFunction() {}", "java", "autos")).toEqual([]);
  });

  it("rejects an inline package header instead of placing imports inside the class", () => {
    const source = "package frc.robot; class Autos { void build() {} }";
    const [target] = findSourceDestinations(source, "java", "autos");
    expect(() => initializeAtDestination(source, "java", sections("autos", "java"), target)).toThrow(/separate lines|own line/);
  });

  it("offers a module-count validation constructor without offering periodic callbacks", () => {
    const source = `class Drive extends GoalSubsystem {
  private final Module[] modules;
  public Drive(GyroIO gyroIO, ModuleIO... moduleIOs) {
    super("Drive", Goal.DRIVE, State.DRIVING);
    this.gyroIO = gyroIO;
    if (moduleIOs.length != DriveConstants.moduleConfigs.length) {
      throw new IllegalArgumentException("Incorrect module count");
    }
    modules = new Module[moduleIOs.length];
    for (int i = 0; i < moduleIOs.length; i++) {
      modules[i] = new Module(i, DriveConstants.moduleConfigs[i], moduleIOs[i]);
    }
    lastModulePositions = copyModulePositions(getModulePositions());
    poseEstimator = new PoseEstimator(kinematics, getModulePositions());
    OdometryThreads.startRegistered();
    PathPlannerSetup.configureDrive(this);
    sysId = new SysIdRoutine(
        new SysIdRoutine.Config(null, null, null, (s) -> Logger.recordOutput("State", s.toString())),
        new SysIdRoutine.Mechanism((voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }
  @Override protected void updateInputs() { updateOdometry(); }
  @Override protected void afterPeriodic() { log(); }
}
`;
    const destinations = findSourceDestinations(source, "java", "config");
    expect(destinations).toHaveLength(1);
    expect(destinations[0].kind).toBe("constructor");
    expect(destinations[0].className).toBe("Drive");
    expect(source.slice(destinations[0].bodyStart, destinations[0].bodyEnd)).toContain("PathPlannerSetup.configureDrive(this)");
    expect(destinations[0].declarationOffset).toBeLessThan(destinations[0].bodyStart);
    const result = initializeAtDestination(source, "java", configurationSections("java"), destinations[0]);
    expect(result.contents.indexOf("TEMPO_CONFIG =")).toBeLessThan(result.contents.indexOf("private final Module[]"));
    expect(result.contents.indexOf("Tempo.configure(")).toBeGreaterThan(result.contents.indexOf("sysId = new SysIdRoutine"));
    expect(result.contents.indexOf("Tempo.configure(")).toBeLessThan(result.contents.indexOf("protected void updateInputs"));
    expect(findSourceDestinations(result.contents, "java", "config")).toHaveLength(1);
  });

  it.each([
    "if (invalid) throw new Exception(); initialize();",
    "if (invalid) { throw new Exception(); } else { initialize(); }",
    "try { initialize(); } catch (Exception exception) { report(exception); }",
    "Supplier<Pose> getter = () -> { return getPose(); }; initialize();",
  ])("allows initialization to complete after validation or callback setup: %s", (body) => {
    expect(findSourceDestinations(`class Drive { Drive() { ${body} } }`, "java", "config")).toHaveLength(1);
  });

  it.each([
    "{ throw new Exception(); }",
    "if (invalid) { throw new Exception(); } else { throw new Exception(); }",
    "if (true) { throw new Exception(); }",
    "try { initialize(); } finally { throw new Exception(); }",
    "do { throw new Exception(); } while (condition);",
    "while ((true)) {}",
  ])("excludes constructors that cannot reach generated setup: %s", (body) => {
    expect(findSourceDestinations(`class Drive { Drive() { ${body} } }`, "java", "config")).toEqual([]);
  });
});

describe("Python source destinations", () => {
  it("finds functions and instance methods while filtering config destinations", () => {
    const source = `class Drive:
    def __init__(self, hardware):
        self.hardware = hardware

    @staticmethod
    def build():
        pass

    @classmethod
    def setup(cls):
        pass

    def configure(
        self,
        mode: int = 2,
    ) -> None:
        initialize()

def autos():
    pass
`;
    expect(findSourceDestinations(source, "python", "autos")).toHaveLength(5);
    const config = findSourceDestinations(source, "python", "config");
    expect(config).toHaveLength(1);
    expect(config[0].kind).toBe("constructor");
    expect(findSourceDestinations(source, "python", "autos")[3].label).toContain("Drive.configure(self, mode: int = 2,)");
  });

  it("preserves method and module docstrings and future imports", () => {
    const source = `"""Robot module."""
from __future__ import annotations

class Autos:
    def build(self):
        """Build routes.
        The caller registers them.
        """
        register()
`;
    const [target] = findSourceDestinations(source, "python", "autos");
    const { contents } = initializeAtDestination(source, "python", sections("autos", "python"), target);
    expect(contents.startsWith('"""Robot module."""\nfrom __future__ import annotations\n# tempo:begin autos-imports')).toBe(true);
    expect(contents).toContain('        """\n        # tempo:begin autos\n        generated()');
    expect(contents.indexOf("generated()")).toBeLessThan(contents.indexOf("register()"));
  });

  it("places configuration before a terminal return and after nested initialization blocks", () => {
    const source = "class Drive:\n    def __init__(self):\n        if hardware:\n            initialize()\n        return\n";
    const [target] = findSourceDestinations(source, "python", "config");
    const result = initializeAtDestination(source, "python", sections("config", "python"), target);
    expect(result.contents).toContain("            initialize()\n        # tempo:begin config");
    expect(result.contents).toContain("        # tempo:end config\n        return\n");
  });

  it.each(["if disabled:\n            return", "if disabled: return", "return\n        initialize()", "yield value", "raise ValueError()"])("excludes unsafe configuration flow: %s", (body) => {
    const source = `class Drive:\n    def __init__(self):\n        ${body}\n`;
    expect(findSourceDestinations(source, "python", "config")).toEqual([]);
  });

  it("does not offer nested functions or fake methods in strings", () => {
    const source = `"""
def fake():
    pass
"""
def build():
    def nested():
        return 2
    register(nested)
`;
    expect(findSourceDestinations(source, "python", "autos").map((entry) => entry.label)).toEqual(["build() · line 5"]);
  });

  it("excludes one-line Python suites and config functions without self", () => {
    expect(findSourceDestinations("def build(): pass\n", "python", "autos")).toEqual([]);
    expect(findSourceDestinations("class Drive:\n    def __init__(other):\n        pass\n", "python", "config")).toEqual([]);
  });

  it("handles a method containing only a docstring", () => {
    const source = 'class Drive:\n    def __init__(self):\n        """Configure drive."""\n';
    const [target] = findSourceDestinations(source, "python", "config");
    const result = initializeAtDestination(source, "python", sections("config", "python"), target);
    expect(result.contents).toContain('        """Configure drive."""\n        # tempo:begin config');
  });

  it.each(['("Configure drive.")', '(\n            "Configure "\n            "drive."\n        )', 'r"Configure drive."', '"Configure " "drive."'])("preserves a %s docstring", (docstring) => {
    const source = `class Drive:\n    def configure(self):\n        ${docstring}\n        initialize()\n`;
    const [target] = findSourceDestinations(source, "python", "autos");
    const { contents } = initializeAtDestination(source, "python", sections("autos", "python"), target);
    expect(contents).toContain(docstring);
    expect(contents.indexOf("# tempo:begin autos\n")).toBeGreaterThan(contents.indexOf(docstring));
    expect(contents.indexOf("generated()")).toBeLessThan(contents.indexOf("initialize()"));
  });

  it("does not insert configuration into a multiline string assignment", () => {
    const source = 'class Drive:\n    def __init__(self):\n        self.text = """\n        example\n        """\n';
    const [target] = findSourceDestinations(source, "python", "config");
    const { contents } = initializeAtDestination(source, "python", sections("config", "python"), target);
    expect(contents).toContain('        example\n        """\n        # tempo:begin config');
  });

  it("does not split explicit or implicit line continuations", () => {
    const source = "class Drive:\n    def __init__(self):\n        value = first + \\\nsecond\n        self.hardware = (\n            configure(value)\n        )\n";
    const [target] = findSourceDestinations(source, "python", "config");
    const { contents } = initializeAtDestination(source, "python", sections("config", "python"), target);
    expect(contents).toContain("            configure(value)\n        )\n        # tempo:begin config");
  });

  it.each(['"unfinished', '"""unfinished', '"broken\nstring"'])("rejects an unterminated string: %s", (literal) => {
    expect(findSourceDestinations(`class Drive:\n    def __init__(self):\n        value = ${literal}\n`, "python", "config")).toEqual([]);
  });

  it("does not mistake a decorated class method named self for an instance method", () => {
    const source = "class Drive:\n    @builtins.classmethod\n    def __init__(self):\n        pass\n";
    expect(findSourceDestinations(source, "python", "config")).toEqual([]);
  });

  it.each(["True", "1"])("does not append configuration after while %s", (condition) => {
    const source = `class Drive:\n    def __init__(self):\n        while ${condition}:\n            run()\n`;
    expect(findSourceDestinations(source, "python", "config")).toEqual([]);
  });

  it.each(["if invalid:\n            raise ValueError()", "if invalid: raise ValueError()"])("accepts conditional input validation: %s", (guard) => {
    const source = `class Drive:\n    def __init__(self):\n        ${guard}\n        initialize()\n`;
    expect(findSourceDestinations(source, "python", "config")).toHaveLength(1);
  });

  it.each([
    "if invalid:\n            raise ValueError()\n        else:\n            raise ValueError()",
    "if True:\n            raise ValueError()",
    "while (True):\n            run()",
  ])("excludes Python constructors without a completing branch: %s", (body) => {
    expect(findSourceDestinations(`class Drive:\n    def __init__(self):\n        ${body}\n`, "python", "config")).toEqual([]);
  });
});

describe("C++ source destinations", () => {
  it("finds qualified constructors, const methods and namespace functions", () => {
    const source = `#include "Drive.h"
namespace robot {
Drive::Drive() {
  initialize();
}
void Drive::Build() const {
  registerAutos();
}
void BuildAutos() {}
}
`;
    expect(findSourceDestinations(source, "cpp", "autos").map((entry) => entry.label)).toEqual([
      "Drive::Drive() · line 3", "Drive::Build() · line 6", "BuildAutos() · line 9",
    ]);
    expect(findSourceDestinations(source, "cpp", "config")).toHaveLength(1);
  });

  it("supports parenthesized constructor initializers and inline instance methods", () => {
    const source = `Drive::Drive(Hardware hardware) : hardware_(hardware), ready_(false) {
  initialize();
}
class Drive {
  void Configure() noexcept {}
  static void StaticConfigure() {}
};
`;
    const config = findSourceDestinations(source, "cpp", "config");
    expect(config).toHaveLength(1);
    expect(config[0].label).toContain("Drive::Drive(Hardware hardware)");
    const { contents } = initializeAtDestination(source, "cpp", sections("config", "cpp"), config[0]);
    expect(contents).toContain("  initialize();\n  // tempo:begin config\n  generated();");
  });

  it("excludes ambiguous initializer braces, macros, lambdas and conditional definitions", () => {
    const source = `Drive::Drive() : hardware_{1} { initialize(); }
MACRO(Build) { run(); }
auto callback = [] { run(); };
#if ENABLED
void Build() {}
#endif
void Actual() {}
`;
    expect(findSourceDestinations(source, "cpp", "autos").map((entry) => entry.label)).toEqual(["Actual() · line 7"]);
  });

  it("ignores braces and function-looking text inside raw strings and comments", () => {
    const source = '#include "Drive.h"\nconst char* text = R"tag(void Fake() { })tag";\n/* void Hidden() {} */\nDrive::Drive() { initialize(); }\n';
    const config = findSourceDestinations(source, "cpp", "config");
    expect(config).toHaveLength(1);
    const result = initializeAtDestination(source, "cpp", sections("config", "cpp"), config[0]);
    expect(result.contents).toContain('R"tag(void Fake() { })tag";');
    expect(result.contents).toContain("// tempo:begin config");
  });

  it("does not offer functions declared inside a continued macro", () => {
    const source = "#define SETUP \\\nvoid Fake() {}\nvoid Actual() {}\n";
    expect(findSourceDestinations(source, "cpp", "autos").map((entry) => entry.label)).toEqual(["Actual() · line 3"]);
  });

  it("does not interpret raw-string contents as preprocessor conditions", () => {
    const source = 'const char* text = R"tag(\n#if EXAMPLE\n)tag";\nvoid Actual() {}\n';
    expect(findSourceDestinations(source, "cpp", "autos").map((entry) => entry.label)).toEqual(["Actual() · line 4"]);
  });
});

describe("source insertion safeguards", () => {
  it.each<SourceLanguage>(["java", "python", "cpp"])("preserves BOM and CRLF for %s", (language) => {
    const source = "\uFEFF" + (language === "python" ? "class Drive:\n    def __init__(self):\n        initialize()\n" : "class Drive {\n    Drive() {\n        initialize();\n    }\n}\n").replace(/\n/g, "\r\n");
    const [target] = findSourceDestinations(source, language, "config");
    const result = initializeAtDestination(source, language, sections("config", language), target);
    expect(result.contents.startsWith("\uFEFF")).toBe(true);
    expect(result.contents.replace(/\r\n/g, "")).not.toContain("\n");
    expect(result.baseline.config).toContain("\r\n");
  });

  it("rejects a stale destination after source structure changes", () => {
    const source = "class Autos { void build() {} }";
    const [target] = findSourceDestinations(source, "java", "autos");
    expect(() => initializeAtDestination(source.replace("build", "renamed"), "java", sections("autos", "java"), target)).toThrow("selected method changed");
  });

  it("rejects mismatched sections for an otherwise valid destination", () => {
    const source = "class Autos { void build() {} }";
    const [target] = findSourceDestinations(source, "java", "autos");
    expect(() => initializeAtDestination(source, "java", sections("config", "java"), target)).toThrow("do not match");
  });

  it.each<SourceLanguage>(["java", "python", "cpp"])("splits configuration declaration and constructor wiring for %s", (language) => {
    const source = language === "python" ? 'class Drive:\n    """Robot drivetrain."""\n\n    def __init__(self):\n        initialize()\n\n    def periodic(self):\n        update()\n'
      : language === "cpp" ? '#include "Drive.h"\nnamespace robot {\nDrive::Drive() {\n  Initialize();\n}\nvoid Drive::Periodic() { Update(); }\n}\n'
      : 'class Drive {\n  Drive() {\n    initialize();\n  }\n  void periodic() { update(); }\n}\n';
    const [target] = findSourceDestinations(source, language, "config");
    const result = initializeAtDestination(source, language, configurationSections(language), target);
    const regions = inspectManagedSource(result.contents, language);
    expect(regions.map((region) => region.id)).toEqual(["config-imports", "config-declaration", "config"]);
    const [updated] = findSourceDestinations(result.contents, language, "config");
    expect(updated).toBeDefined();
    expect(updated.className).toBe("Drive");
    expect(updated.declarationScope).toBe(language === "cpp" ? "namespace" : "class");
    const configure = result.contents.indexOf(language === "cpp" ? "tempo::wpi::configure" : "Tempo.configure");
    expect(configure).toBeGreaterThan(updated.bodyStart);
    expect(configure).toBeLessThan(updated.bodyEnd);
    const declaration = result.contents.indexOf(language === "cpp" ? "static const auto" : "TEMPO_CONFIG =");
    expect(declaration).toBeGreaterThanOrEqual(updated.classBodyStart);
    expect(declaration).toBeLessThan(updated.bodyStart);
    if (language === "python") expect(declaration).toBeGreaterThan(result.contents.indexOf('"""Robot drivetrain."""'));
  });

  it.each<SourceLanguage>(["java", "cpp"])("supports class configuration declarations in an inline %s class", (language) => {
    const source = language === "java" ? "class Drive { public Drive() { initialize(); } }" : "class Drive { public: Drive() { initialize(); } };";
    const [target] = findSourceDestinations(source, language, "config");
    expect(target.declarationScope).toBe("class");
    const result = initializeAtDestination(source, language, configurationSections(language), target);
    const [updated] = findSourceDestinations(result.contents, language, "config");
    expect(updated).toBeDefined();
    expect(result.contents.indexOf("tempo:begin config-declaration")).toBeLessThan(result.contents.indexOf("Drive()"));
    expect(result.contents.indexOf("tempo:begin config\n")).toBeGreaterThan(result.contents.indexOf("initialize();"));
  });

  it.each<SourceLanguage>(["java", "python", "cpp"])("validates direct config declaration scope for %s", (language) => {
    const declaration = configurationSections(language).find((section) => section.id === "config-declaration")!.text;
    const source = language === "python" ? `class Drive:\n    ${declaration}\n    def __init__(self):\n        initialize()\n`
      : language === "java" ? `class Drive {\n  ${declaration}\n  Drive() { initialize(); }\n}\n`
      : `${declaration}\nDrive::Drive() { Initialize(); }\n`;
    const [target] = findSourceDestinations(source, language, "config");
    const start = source.indexOf(declaration);
    expect(isConfigDeclarationAtScope(source, language, target, start, start + declaration.length)).toBe(true);
    const withCrLf = source.replace(/\n/g, "\r\n");
    const [crlfTarget] = findSourceDestinations(withCrLf, language, "config");
    const crlfStart = withCrLf.indexOf(declaration);
    expect(isConfigDeclarationAtScope(withCrLf, language, crlfTarget, crlfStart, crlfStart + declaration.length)).toBe(true);
  });

  it.each<SourceLanguage>(["java", "python", "cpp"])("rejects a declaration moved into another method for %s", (language) => {
    const declaration = configurationSections(language).find((section) => section.id === "config-declaration")!.text;
    const source = language === "python" ? `class Drive:\n    def __init__(self):\n        initialize()\n    def periodic(self):\n        update()\n        ${declaration}\n`
      : language === "java" ? `class Drive {\n  Drive() { initialize(); }\n  void periodic() { update(); ${declaration} }\n}\n`
      : `Drive::Drive() { Initialize(); }\nvoid Drive::Periodic() { Update(); ${declaration} }\n`;
    const [target] = findSourceDestinations(source, language, "config");
    const start = source.indexOf(declaration);
    expect(isConfigDeclarationAtScope(source, language, target, start, start + declaration.length)).toBe(false);
  });

  it.each<SourceLanguage>(["java", "python", "cpp"])("rejects a declaration inside a nested scope for %s", (language) => {
    const declaration = configurationSections(language).find((section) => section.id === "config-declaration")!.text;
    const source = language === "python" ? `class Drive:\n    def __init__(self):\n        initialize()\n    class Nested:\n        ${declaration}\n`
      : language === "java" ? `class Drive {\n  Drive() { initialize(); }\n  class Nested { ${declaration} }\n}\n`
      : `namespace robot {\nDrive::Drive() { Initialize(); }\nnamespace nested { ${declaration} }\n}\n`;
    const [target] = findSourceDestinations(source, language, "config");
    const start = source.indexOf(declaration);
    expect(isConfigDeclarationAtScope(source, language, target, start, start + declaration.length)).toBe(false);
  });

  it("requires a complete declaration instead of a token fragment or string content", () => {
    const source = 'class Drive {\n  static final String EXAMPLE = "TEMPO_CONFIG = buildConfig();";\n  Drive() {}\n}\n';
    const [target] = findSourceDestinations(source, "java", "config");
    const fragment = "TEMPO_CONFIG = buildConfig();";
    const start = source.indexOf(fragment);
    expect(isConfigDeclarationAtScope(source, "java", target, start, start + fragment.length)).toBe(false);
    expect(isConfigDeclarationAtScope(source, "java", target, -1, source.length)).toBe(false);
    expect(isConfigDeclarationAtScope(source, "java", target, source.indexOf("EXAMPLE"), source.indexOf(";\n") + 1)).toBe(false);
  });

  it.each<[SourceLanguage, string, string]>([
    ["java", "tests/robot/java_sim/src/main/java/frc/robot/subsystems/drive/Drive.java", "Drive(GyroIO gyroIO"],
    ["python", "examples/python/2026/ctre_swerve/robotcontainer.py", "RobotContainer.__init__(self)"],
    ["cpp", "tests/robot/cpp_docs/src/main/cpp/subsystems/Drivetrain.cpp", "Drivetrain::Drivetrain()"],
  ])("connects inside the maintained %s robot project", (language, path, label) => {
    const source = readFileSync(resolve(repoRoot, path), "utf8");
    const target = findSourceDestinations(source, language, "config").find((entry) => entry.label.startsWith(label));
    expect(target).toBeDefined();
    const result = initializeAtDestination(source, language, sections("config", language), target!);
    expect(inspectManagedSource(result.contents, language)).toHaveLength(2);
  });
});
