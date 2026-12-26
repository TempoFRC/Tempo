import { beforeEach, describe, expect, it } from "vitest";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../bindings/bindingsModel";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { autosFileCode } from "./syncPayload";
import { javaAutoMembers } from "./javaAutoMembers";

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState({ paths: {}, autos: {} });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useSettingsStore.setState({ defaultLang: "java" });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useBindingsStore.setState({ bindings: structuredClone(EMPTY_WORKSPACE_BINDINGS) });
  usePackStore.setState(usePackStore.getInitialState(), true);
});

describe("Java auto members", () => {
  it("exposes generated path and Setlist definitions as final fields without a constructor", () => {
    const route: PathProject = { id: "route", name: "Route", createdAt: 0, updatedAt: 0,
      fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 4, maxC: 5,
      waypoints: [{ x: 1, y: 2, heading: { fixedRad: 0 } }, { x: 3, y: 2, heading: "any" }] };
    useProjectStore.setState({ paths: { route }, autos: { auto: { id: "auto", name: "Routine", createdAt: 0, updatedAt: 0,
      root: { kind: "group", type: "sequence", id: "root", children: [{ kind: "composer", id: "step", composerId: "route" }] } } } });
    const body = autosFileCode(useSettingsStore.getState().defaultLang).body;
    const members = javaAutoMembers(body);
    expect(members).toContain("public final Composer route = Composer");
    expect(members).toContain("public final Setlist routine = Setlist.named");
    expect(members).toContain(".drive(route)");
    expect(members).not.toContain("{");
    expect(members).not.toMatch(/\b(?:public|private|protected)\s+\w+\s*\(/);
    expect(members.indexOf("Composer route")).toBeLessThan(members.indexOf("Setlist routine"));
  });

  it("keeps quoted delimiters inside a declaration intact", () => {
    const body = 'Composer route = Composer.startAt(0, 0, 0);\nSetlist routine = Setlist.named("A; }; \\"quoted\\" {").drive(route);';
    const result = javaAutoMembers(body);
    expect(result).toBe([
      "public final Composer route = Composer.startAt(0, 0, 0);", "",
      'public final Setlist routine = Setlist.named("A; }; \\"quoted\\" {").drive(route);',
    ].join("\n"));
  });

  it.each(["com.tempo.Composer", "com.tempo.wpi.Setlist", "com.tempo.Setlist"])(
    "supports qualified %s after import adaptation", (type) => {
      expect(javaAutoMembers(`${type} value = factory();`)).toBe(`public final ${type} value = factory();`);
    });

  it("ignores delimiters in comments and preserves the comments", () => {
    const result = javaAutoMembers('// } ;\nComposer route = Composer.startAt(0, 0, 0);\n/* { ; */\nSetlist routine = Setlist.named("A").drive(route);\n// trailing');
    expect(result).toContain("// } ;\npublic final Composer route");
    expect(result).toContain("/* { ; */\npublic final Setlist routine");
    expect(result).toMatch(/\/\/ trailing$/);
  });

  it.each([
    "Runnable work = () -> {};", "var path = Composer.startAt(0, 0, 0);", "Composer path;", "Composer path = ;",
    "Composer a = factory(), b = factory();", "Conductor machine = Tempo.conductor();",
    "Command command = routine.command();", "boolean enabled = true;", 'String label = "A";',
    "machine.startIn(\"A\");", "Composer path = factory(); System.exit(0);", "Composer path = factory(]);",
    "Composer path = factory()", 'String value = "unterminated;', "Composer path = factory(); Composer path = other();",
    "public final Composer path = factory();", "{ machine.startIn(\"A\"); }",
  ])("rejects unsupported or incomplete generated input: %s", (body) => {
    expect(() => javaAutoMembers(body)).toThrow(/Generated Java/);
  });

  it("keeps an empty generated body empty", () => {
    expect(javaAutoMembers(" \n\t")).toBe("");
  });
});

describe("Java auto members with bound footprints", () => {
  it("runs the binds in one instance initializer before the fields that run their commands", () => {
    const body = [
      "Composer route = Composer.startAt(new Pose2d(1, 1, new Rotation2d(0))).to(3, 1);",
      'Tempo.commands().bind("Intake", intake, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)));',
      'Tempo.commands().bind("Stow", stow, CommandEffect.clear());',
      'Setlist score = Setlist.named("Score").drive(route).runBefore(intake);',
    ].join("\n\n");
    expect(javaAutoMembers(body)).toBe([
      "public final Composer route = Composer.startAt(new Pose2d(1, 1, new Rotation2d(0))).to(3, 1);",
      '{\n    Tempo.commands().bind("Intake", intake, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)));\n'
        + '    Tempo.commands().bind("Stow", stow, CommandEffect.clear());\n}',
      'public final Setlist score = Setlist.named("Score").drive(route).runBefore(intake);',
    ].join("\n\n"));
    expect(() => javaAutoMembers("intake.schedule();")).toThrow("unsupported top-level statement");
  });
});
