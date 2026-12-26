import { describe, it, expect } from "vitest";
import { generatePathCode } from "./codegen";
import { PathCheckError } from "../features/paths/pathChecks";
import type { PathProject } from "../workspace/projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { emitDocumentCode } from "./emit";
import { generateAutoCode } from "./codegen";
import { AUTO_LOOKUP } from "./testFixtures";
import type { AutoProject } from "../workspace/projectStore";

const path: PathProject = { id: "p1", name: "Drive A", createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 1, y: 4, heading: { fixedRad: 0 } }, { x: 5, y: 4, heading: "any" }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 3.5, maxA: 4, maxC: 5 };

describe("generatePathCode", () => {
  it.each(["java", "python", "cpp"] as const)("%s names an accented path the same alone and inside an auto", (language) => {
    const accented: PathProject = { ...path, id: "cafe", name: "Café run" };
    const auto: AutoProject = { id: "a1", name: "Auto", createdAt: 0, updatedAt: 0, startPose: null,
      root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "use", composerId: "cafe" }] } };
    const inAuto = generateAutoCode(auto, language, { ...AUTO_LOOKUP, composer: (id) => id === "cafe" ? accented : undefined });
    expect(inAuto.ok).toBe(true);
    const symbol = language === "python" ? "cafe_run" : "cafeRun";
    if (inAuto.ok) expect(inAuto.value.source).toContain(symbol);
    expect(generatePathCode(accented, language)).toContain(symbol);
  });

  it.each(["java", "python", "cpp"] as const)("%s resets an explicit arrival before the next default waypoint", (language) => {
    for (const junction of [{ type: "smooth" }, { type: "smooth", fraction: 0.4 },
      { type: "stop" }, { type: "wait", seconds: 1 }] as const) {
      const code = generatePathCode({ ...path, waypoints: [path.waypoints[0],
        { x: 3, y: 4, heading: "any", junction }, { x: 5, y: 4, heading: "any" },
        { x: 7, y: 4, heading: "any" }] }, language);
      const reset = language === "cpp" ? ".arrival(tempo::Arrival::Through())" : ".arrival(Arrival.THROUGH)";
      if (junction.type === "smooth" && !("fraction" in junction)) {
        expect(code.match(/\.arrival\(/g)).toHaveLength(1);
        continue;
      }
      expect(code.match(/\.arrival\(/g)).toHaveLength(2);
      expect(code.indexOf(reset)).toBeGreaterThan(code.indexOf(".to(5, 4)"));
      expect(code.indexOf(reset)).toBeLessThan(code.indexOf(".to(7, 4)"));
    }
  });

  it.each(["java", "python", "cpp"] as const)("%s reports unusable acceleration through the editor error boundary", (language) => {
    const failed = emitDocumentCode("path", { ...path, maxA: 0 }, language);
    expect(failed).toMatchObject({ ok: false, issues: [{ message: expect.stringMatching(/acceleration.*greater than zero/i) }] });
    expect(emitDocumentCode("path", path, language).ok).toBe(true);
  });

  it.each(["java", "python", "cpp"] as const)("%s refuses a zero-net preset until the configured current is usable", (language) => {
    const original = useRobotStore.getState().config;
    const config = { ...structuredClone(DEFAULT_ROBOT), driveSpeedAt12V: "4", slip: "24",
      modules: DEFAULT_ROBOT.modules.map((m) => ({ ...m, motor: "NEO", gearing: "6", wheel: "0.05 m" })) };
    const presetPath: PathProject = { ...path, waypoints: [path.waypoints[0], { ...path.waypoints[1], preset: "CAREFUL" }] };
    try {
      useRobotStore.setState({ config });
      expect(emitDocumentCode("path", presetPath, language)).toMatchObject({ ok: false,
        issues: [{ message: expect.stringMatching(/Waypoint 1:.*current.*drivetrain losses/i) }] });
      useRobotStore.setState({ config: { ...config, slip: "80" } });
      expect(emitDocumentCode("path", presetPath, language).ok).toBe(true);
    } finally {
      useRobotStore.setState({ config: original });
    }
  });

  it.each(["java", "python", "cpp"] as const)("%s resets a straight leg back to smooth for the next leg", (language) => {
    const code = generatePathCode({ ...path, waypoints: [
      { x: 2, y: 2, heading: { fixedRad: 0 } },
      { x: 6, y: 2, heading: "any", curve: "smooth" },
      { x: 6, y: 6, heading: "any", curve: "straight" },
      { x: 10, y: 6, heading: "any", curve: "smooth" },
    ] }, language);
    const curves = code.match(/\.curve\([^)]*\)/g);
    expect(curves).toHaveLength(2);
    expect(curves![0].toLowerCase()).toContain("straight");
    expect(curves![1].toLowerCase()).toContain("smooth");
  });

  const deletedFactory = ["Auto", "Factory"].join("");
  const deletedAutoType = ["Tempo", "Auto"].join("");
  const deletedPathType = ["Tempo", "Path"].join("");

  it("Java: defines a directly runnable Composer at the authored pose", () => {
    const code = generatePathCode(path, "java");
    expect(code).toMatch(/^Composer driveA = Composer\n {4}\.startAt\(new Pose2d\(1, 4, new Rotation2d\(0\)\)\)/);
    expect(code).not.toMatch(/\.build\(|\.done\(|\.command\(/);
    expect(code).not.toContain(deletedFactory);
    expect(code).not.toContain(deletedAutoType);
    expect(code).not.toContain(deletedPathType);
  });
  it("Python: defines a directly runnable snake_case Composer", () => {
    const code = generatePathCode(path, "python");
    expect(code).toMatch(/^drive_a = \(Composer\n {4}\.start_at\(Pose2d\(1, 4, Rotation2d\(0\)\)\)/);
    expect(code).not.toMatch(/\.build\(/);
    expect(code).not.toContain(deletedFactory);
    expect(code).not.toContain(deletedPathType);
  });
  it("C++: defines a directly runnable Composer value", () => {
    const code = generatePathCode(path, "cpp");
    expect(code).toMatch(/^auto driveA = tempo::Composer\n {4}::start_at\(tempo::wpilib::Pose2d\{tempo::wpilib::units::meter_t\{1\}, tempo::wpilib::units::meter_t\{4\}, tempo::wpilib::units::radian_t\{0\}\}\)/);
    expect(code).not.toMatch(/\.build\(/);
    expect(code).not.toContain(deletedFactory);
    expect(code).not.toContain(deletedPathType);
  });
  it("normalizes spaces by language", () => {
    const named = { ...path, name: "New Path" };
    expect(generatePathCode(named, "java")).toMatch(/^Composer newPath =/);
    expect(generatePathCode(named, "python")).toMatch(/^new_path =/);
    expect(generatePathCode(named, "cpp")).toMatch(/^auto newPath =/);
  });

  it("aligns the start pose with the remaining route-wide calls", () => {
    const startOnly: PathProject = {
      ...path, name: "New Path", maxV: 100, maxA: 200, maxC: 300,
      waypoints: [{ x: 2.886, y: 6.81, heading: { fixedRad: 0 } }],
    };
    expect(generatePathCode(startOnly, "java")).toBe([
      "Composer newPath = Composer",
      "    .startAt(new Pose2d(2.886, 6.81, new Rotation2d(0)))",
      "    .resetOdometry(true)",
      "    .originAlliance(Alliance.BLUE)",
      "    .limits(100, 200, 300);",
    ].join("\n"));
  });

  it.each(["java", "python", "cpp"] as const)("%s refuses a waypoint command's saved command to run as its window stops, and writes the window without it", (language) => {
    const stopped: PathProject = { ...path, waypoints: [path.waypoints[0],
      { ...path.waypoints[1], events: [{ id: "e", name: "intake", phase: "during", from: 0.2, to: 0.8, onEnd: "stow" }] }] };
    let refusal: unknown;
    try { generatePathCode(stopped, language); } catch (error) { refusal = error; }
    expect(refusal).toBeInstanceOf(PathCheckError);
    expect((refusal as PathCheckError).check).toMatchObject({ code: "stop-command", path: "waypoints.1.events.0.onEnd", waypoint: 1 });
    expect((refusal as PathCheckError).message).toBe(
      "Waypoint 1: Code can't run 'stow' as 'intake' stops. Delete 'intake' and add it again, then add 'stow' as its own command at 80% of the way.");
    const emitted = emitDocumentCode("path", stopped, language);
    expect(emitted.ok).toBe(false);
    if (emitted.ok) return;
    expect(emitted.authored?.text).toContain(".run(0.2, 0.8, intake)");
    expect(emitted.authored?.text).not.toContain("stow");
  });

  it.each(["java", "python", "cpp"] as const)("%s passes a waypoint command's when condition typed as a method as the language takes a check", (language) => {
    const waits: PathProject = { ...path, waypoints: [path.waypoints[0],
      { ...path.waypoints[1], events: [{ id: "e", name: "shoot", phase: "at", condition: { kind: "when", name: "armReady()" } }] }] };
    const code = generatePathCode(waits, language);
    // Java calls the method through a lambda; Python and C++ pass the function itself.
    expect(code).toContain(language === "java" ? ".run(Condition.when(() -> armReady()), shoot)"
      : language === "python" ? ".run(Condition.when(armReady), shoot)" : ".run(tempo::Condition::when(armReady), shoot)");
  });
});
