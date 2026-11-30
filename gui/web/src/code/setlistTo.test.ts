// the drive-to step, the Setlist's `to(target)`: what each language writes for
// it, on the Setlist and as a `Step.to` group member, and what reads back from
// generated and hand-written code, the inline `drive(Tempo.to(target))`
// included.
import { describe, expect, it } from "vitest";
import type { AutoProject } from "../workspace/projectStore";
import type { SetlistNode } from "../features/autos/tree";
import { authoredRegion, emitDocumentCode } from "./emit";
import { parseAutoCode } from "./lowerSetlist";
import type { CodeLang } from "./types";
import { AUTOS, AUTO_LOOKUP, COMMANDS, PATHS } from "./testFixtures";
import type { NamedPose } from "../features/poses/poseStore";
import type { PoseLibrary } from "./poseReferences";
import type { RobotCodeSettings } from "../features/robotCode/destinations";
import { ownFileDestinations } from "../test/destinations";

const LANGS: readonly CodeLang[] = ["java", "python", "cpp"];

const auto = (...children: SetlistNode[]): AutoProject => ({
  id: "to-auto", name: "To Auto", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "root", type: "sequence", children },
});

const EMPTY = auto();
const context = (current: AutoProject = EMPTY) => ({ current, paths: PATHS, autos: AUTOS, commands: COMMANDS });

function emitted(doc: AutoProject, lang: CodeLang, angleUnit: "deg" | "rad" = "rad"): { authored: string; full: string } {
  const result = emitDocumentCode("auto", doc, lang, { auto: AUTO_LOOKUP, angleUnit });
  if (!result.ok) throw new Error(`${lang} did not emit: ${JSON.stringify(result.issues, null, 1)}`);
  return { authored: authoredRegion(result.regions).text, full: result.full };
}

function children(text: string, lang: CodeLang, current: AutoProject = EMPTY): SetlistNode[] {
  const parsed = parseAutoCode(text, lang, context(current));
  if (!parsed.ok) throw new Error(`${lang} did not parse: ${parsed.message}\n${text}`);
  return parsed.doc.root.children;
}

/** `nodes` without ids, a run command's own id included. */
function shape(nodes: readonly SetlistNode[]): unknown {
  return JSON.parse(JSON.stringify(nodes, (key, value) => key === "id" ? undefined : value));
}

const POSE: SetlistNode = { kind: "to", id: "pose", x: 2, y: 6.5, headingRad: 1.5708 };
const POINT: SetlistNode = { kind: "to", id: "point", x: 5.25, y: 1.125 };
const BIASED: SetlistNode = { kind: "to", id: "biased", x: 3, y: 4, headingRad: -0.5236, bias: { dirRad: 0.7854, reachM: 0.8 } };
const WITH_COMMANDS: SetlistNode = {
  kind: "to", id: "run", x: 7, y: 2,
  commands: [
    { id: "c1", phase: "before", commandId: "cmd-aim" },
    { id: "c2", phase: "at", commandId: "cmd-intake", at: { kind: "progress", fraction: 0.5 } },
    { id: "c3", phase: "giveUpAfter", seconds: 4 },
    { id: "c4", phase: "onFailure", commandId: "cmd-shoot" },
    { id: "c5", phase: "at", leg: "target", commandId: "cmd-shoot", at: { kind: "progress", fraction: 0.25 } },
    { id: "c6", phase: "after", leg: "target", commandId: "cmd-aim" },
  ],
};

describe("a drive-to step in generated code", () => {
  it("writes to(x, y, heading) for a pose and to(x, y) for a point", () => {
    const doc = auto(POSE, POINT);
    expect(emitted(doc, "java").authored).toBe([
      'Setlist toAuto = Setlist.named("To Auto")',
      "    .to(2, 6.5, new Rotation2d(1.5708))",
      "    .to(5.25, 1.125);",
    ].join("\n"));
    expect(emitted(doc, "python").authored).toBe([
      'to_auto = (Setlist.named("To Auto")',
      "    .to(2, 6.5, 1.5708)",
      "    .to(5.25, 1.125))",
    ].join("\n"));
    expect(emitted(doc, "cpp").authored).toBe([
      'auto toAuto = tempo::Setlist::named("To Auto");',
      "toAuto.to(2, 6.5, 1.5708);",
      "toAuto.to(5.25, 1.125);",
    ].join("\n"));
  });

  it("writes the heading in the angle unit the source uses", () => {
    const doc = auto(POSE);
    expect(emitted(doc, "java", "deg").authored).toContain(".to(2, 6.5, Rotation2d.fromDegrees(90))");
    expect(emitted(doc, "python", "deg").authored).toContain(".to(2, 6.5, math.radians(90))");
    expect(emitted(doc, "python", "deg").full).toContain("import math");
    expect(emitted(doc, "cpp", "deg").authored).toContain(".to(2, 6.5, tempo::angles::deg(90))");
    expect(emitted(doc, "cpp", "deg").full).toContain("#include <tempo/Angles.h>");
  });

  it("writes a bias last, and includes Bias.h for C++", () => {
    const doc = auto(BIASED);
    expect(emitted(doc, "java").authored).toContain(".to(3, 4, new Rotation2d(-0.5236), Bias.toward(0.7854, 0.8))");
    expect(emitted(doc, "python").authored).toContain(".to(3, 4, -0.5236, Bias.toward(0.7854, 0.8))");
    const cpp = emitted(doc, "cpp");
    expect(cpp.authored).toContain(".to(3, 4, -0.5236, tempo::Bias::Toward(0.7854_rad, 0.8_m));");
    expect(cpp.full).toContain("#include <tempo/Bias.h>");
    expect(emitted(auto(POSE), "cpp").full).not.toContain("#include <tempo/Bias.h>");
  });

  it("writes the step's commands after it, the target's under .at(1)", () => {
    expect(emitted(auto(WITH_COMMANDS), "java").authored).toBe([
      'Setlist toAuto = Setlist.named("To Auto")',
      "    .to(7, 2)",
      "        .runBefore(aimCommand)",
      "        .run(0.5, intakeCommand)",
      "        .giveUpAfter(Seconds.of(4))",
      "        .runOnFailure(shootCommand)",
      "        .at(1)",
      "            .run(0.25, shootCommand)",
      "            .runAfter(aimCommand);",
    ].join("\n"));
  });

  it.each(LANGS)("writes Step.to for a group member and a side of a check in %s", (lang) => {
    const doc = auto(
      { kind: "group", id: "g", type: "deadline", children: [
        { ...POSE, id: "lead", commands: [{ id: "c", phase: "at", commandId: "cmd-intake", at: { kind: "progress", fraction: 0.75 } }] } as SetlistNode,
        { kind: "command", id: "stow", commandId: "cmd-shoot" },
      ] },
      { kind: "check", id: "check", condition: { kind: "matchTime", seconds: 12 }, yes: POINT as never, no: null },
    );
    const { authored, full } = emitted(doc, lang);
    const step = lang === "cpp" ? "tempo::Step::to" : "Step.to";
    expect(authored).toContain(`${step}(2, 6.5, ${lang === "java" ? "new Rotation2d(1.5708)" : "1.5708"})`);
    expect(authored).toContain(`${step}(5.25, 1.125)`);
    expect(authored).toMatch(/Step(?:\.|::)to\(2, 6\.5, [^\n]*\n\s+\.run\(0\.75, /);
    if (lang !== "cpp") expect(full).toMatch(lang === "java" ? /import com\.tempo\.wpi\.Step;/ : /from tempo\.wpi import Setlist, Step/);
  });

  it.each(LANGS)("never writes drive(Tempo.to(...)) in %s", (lang) => {
    const { full } = emitted(auto(POSE, POINT, BIASED, WITH_COMMANDS), lang);
    expect(full).not.toMatch(/drive\(\s*(?:tempo::)?Tempo(?:\.|::)to/);
  });

  it("writes a target only robot code has as it is, in its own language alone", () => {
    const doc = auto({ kind: "to", id: "code", x: 0, y: 0, code: { lang: "java", text: "FieldConstants.STATION_LEFT" } });
    expect(emitted(doc, "java").authored).toContain(".to(FieldConstants.STATION_LEFT);");
    const python = emitDocumentCode("auto", doc, "python", { auto: AUTO_LOOKUP });
    expect(python.ok).toBe(false);
    if (!python.ok) expect(python.issues[0].code).toBe("code_only_language");
  });
});

describe("a drive-to step read back from code", () => {
  it.each(LANGS)("round-trips every form through generated %s", (lang) => {
    const doc = auto(POSE, POINT, BIASED, WITH_COMMANDS,
      { kind: "group", id: "g", type: "parallel", children: [{ ...POINT, id: "member" } as SetlistNode, { kind: "command", id: "cmd", commandId: "cmd-aim" }] },
      { kind: "composer", id: "path", composerId: "depot-run" });
    for (const unit of ["rad", "deg"] as const) {
      const parsed = parseAutoCode(emitted(doc, lang, unit).authored, lang, context(doc));
      expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
      if (parsed.ok) expect(parsed.doc.root).toEqual(doc.root);
    }
  });

  it.each(LANGS)("reads generated %s into an empty auto as the same steps", (lang) => {
    const doc = auto(POSE, POINT, BIASED, WITH_COMMANDS);
    expect(shape(children(emitted(doc, lang).authored, lang))).toEqual(shape(doc.root.children));
  });

  it("reads the WPILib geometry forms of each language", () => {
    // a document holds an angle to 0.0001 rad.
    const pose = [{ kind: "to", x: 2, y: 6.5, headingRad: 1.5708 }];
    const point = [{ kind: "to", x: 5.25, y: 1.125 }];
    expect(shape(children('Setlist a = Setlist.named("A")\n    .to(new Pose2d(2.0, 6.5, Rotation2d.fromDegrees(90)));', "java"))).toEqual(pose);
    expect(shape(children('Setlist a = Setlist.named("A")\n    .to(new Translation2d(5.25, 1.125));', "java"))).toEqual(point);
    expect(shape(children('a = (Setlist.named("A")\n    .to(Pose2d(2.0, 6.5, Rotation2d.fromDegrees(90))))', "python"))).toEqual(pose);
    expect(shape(children('a = (Setlist.named("A")\n    .to(Translation2d(5.25, 1.125)))', "python"))).toEqual(point);
    expect(shape(children('auto a = tempo::Setlist::named("A");\na.to(tempo::wpilib::Pose2d{5.25_m, 1.125_m, 90_deg});', "cpp")))
      .toEqual([{ kind: "to", x: 5.25, y: 1.125, headingRad: 1.5708 }]);
    expect(shape(children('auto a = tempo::Setlist::named("A");\na.to(tempo::wpilib::Translation2d{5.25_m, 1.125_m});', "cpp"))).toEqual(point);
  });

  it("reads Python's keyword arguments", () => {
    expect(shape(children('a = (Setlist.named("A")\n    .to(2.0, 6.5, heading=0.5, bias=Bias.toward(0.25, 0.6)))', "python")))
      .toEqual([{ kind: "to", x: 2, y: 6.5, headingRad: 0.5, bias: { dirRad: 0.25, reachM: 0.6 } }]);
    expect(shape(children('a = (Setlist.named("A")\n    .to(2.0, y=6.5))', "python"))).toEqual([{ kind: "to", x: 2, y: 6.5 }]);
    expect(shape(children('a = (Setlist.named("A")\n    .to(Translation2d(2.0, 6.5), 0.5))', "python"))).toEqual([{ kind: "to", x: 2, y: 6.5, headingRad: 0.5 }]);
  });

  it.each<[CodeLang, string]>([
    ["java", 'Setlist a = Setlist.named("A")\n    .drive(Tempo.to(5.0, 2.0))\n        .runAfter(aimCommand);'],
    ["python", 'a = (Setlist.named("A")\n    .drive(Tempo.to(5.0, 2.0))\n        .run_after(aim_command))'],
    ["cpp", 'auto a = tempo::Setlist::named("A");\na.drive(tempo::Tempo::to(5.0, 2.0))\n    .run_after(Aim);'],
  ])("reads drive(Tempo.to(target)) as the same step in %s", (lang, text) => {
    expect(shape(children(text, lang))).toEqual([{ kind: "to", x: 5, y: 2, commands: [{ phase: "after", commandId: "cmd-aim" }] }]);
  });

  it("writes the step back as to(target) once drive(Tempo.to(target)) is read", () => {
    const read = children('Setlist a = Setlist.named("To Auto")\n    .drive(Tempo.to(5.0, 2.0));', "java");
    expect(emitted(auto(...read), "java").authored).toContain("    .to(5, 2);");
  });

  it.each<[CodeLang, string]>([
    ["java", 'Setlist a = Setlist.named("A")\n    .drive(Tempo.to(5.0, 2.0).to(6.0, 2.0));'],
    ["python", 'a = (Setlist.named("A")\n    .drive(Tempo.to(5.0, 2.0).to(6.0, 2.0)))'],
    ["cpp", 'auto a = tempo::Setlist::named("A");\na.drive(tempo::Tempo::to(5.0, 2.0).to(6.0, 2.0));'],
  ])("keeps a longer inline route out of the step in %s", (lang, text) => {
    const parsed = parseAutoCode(text, lang, context());
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.message).toMatch(/more than one waypoint has no step in the editor/);
  });

  it.each<[CodeLang, string, string]>([
    ["java", 'Setlist a = Setlist.named("A")\n    .to(STATION_LEFT)\n        .run(0.5, intakeCommand);', "STATION_LEFT"],
    ["java", 'Setlist a = Setlist.named("A")\n    .to(FieldConstants.station())\n        .run(0.5, intakeCommand);', "FieldConstants.station()"],
    ["python", 'a = (Setlist.named("A")\n    .to(STATION_LEFT)\n        .run(0.5, intake_command))', "STATION_LEFT"],
    ["cpp", 'auto a = tempo::Setlist::named("A");\na.to(field::kStationLeft)\n    .run(0.5, Intake);', "field::kStationLeft"],
  ])("keeps a target named in %s robot code as code only", (lang, text, name) => {
    const read = children(text, lang);
    expect(shape(read)).toEqual([{ kind: "to", x: 0, y: 0, code: { lang, text: name },
      commands: [{ phase: "at", commandId: "cmd-intake", at: { kind: "progress", fraction: 0.5 } }] }]);
    expect(emitted(auto(...read), lang).authored).toContain(`.to(${name})`);
  });

  it("refuses a lambda target with what to write instead", () => {
    const parsed = parseAutoCode('Setlist a = Setlist.named("A")\n    .to(() -> vision.target());', "java", context());
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.message).toMatch(/Name a function in robot code and pass its name/);
  });

  it("scopes .at(1) to the target and refuses .at(2) in the bindings' words", () => {
    expect(shape(children('Setlist a = Setlist.named("A")\n    .to(5.0, 2.0)\n        .at(1)\n            .runAfter(aimCommand);', "java")))
      .toEqual([{ kind: "to", x: 5, y: 2, commands: [{ phase: "after", leg: "target", commandId: "cmd-aim" }] }]);
    const parsed = parseAutoCode('Setlist a = Setlist.named("A")\n    .to(5.0, 2.0)\n        .at(2);', "java", context());
    expect(parsed).toMatchObject({ ok: false, message: ".at(2) is not a waypoint of the route from the robot's pose, which has 1 waypoint." });
  });

  it("refuses a heading that is not finite, as Composer.to does", () => {
    const parsed = parseAutoCode('Setlist a = Setlist.named("A")\n    .to(new Pose2d(1.0, 2.0, new Rotation2d(Double.NaN)));', "java", context());
    expect(parsed.ok).toBe(false);
  });
});

describe("a drive-to step linked to a saved waypoint", () => {
  const POSES: NamedPose[] = [
    { id: "pose-hub", name: "Hub shot", kind: "waypoint", x: 2, y: 6.5, headingRad: 1.5708, createdAt: 1, updatedAt: 1 },
    { id: "pose-depot", name: "Depot", kind: "waypoint", x: 0.6, y: 1.2, headingRad: 0, createdAt: 2, updatedAt: 2 },
    { id: "pose-tower", name: "Tower", kind: "landmark", x: 4.6, y: 4, createdAt: 3, updatedAt: 3 },
  ];
  const library: PoseLibrary = { poses: POSES, destinations: ownFileDestinations() };
  const linkedEmit = (doc: AutoProject, lang: CodeLang, poses: PoseLibrary = library) => {
    const result = emitDocumentCode("auto", doc, lang, { auto: { ...AUTO_LOOKUP, poses }, angleUnit: "rad" });
    if (!result.ok) throw new Error(`${lang} did not emit: ${JSON.stringify(result.issues, null, 1)}`);
    return { authored: authoredRegion(result.regions).text, full: result.full };
  };
  const linkedChildren = (text: string, lang: CodeLang, current: AutoProject = EMPTY, poses: PoseLibrary = library) => {
    const parsed = parseAutoCode(text, lang, { ...context(current), poses });
    if (!parsed.ok) throw new Error(`${lang} did not parse: ${parsed.message}\n${text}`);
    return parsed.doc.root.children;
  };
  const LINKED: SetlistNode = { kind: "to", id: "linked", x: 2, y: 6.5, headingRad: 1.5708, poseId: "pose-hub" };
  const LINKED_BIASED: SetlistNode = { kind: "to", id: "linked-biased", x: 0.6, y: 1.2, headingRad: 0, poseId: "pose-depot", bias: { dirRad: 0.7854, reachM: 0.8 } };

  it("writes the waypoint's constant in place of the numbers, with the poses file brought in", () => {
    const doc = auto(LINKED, LINKED_BIASED, POINT);
    const java = linkedEmit(doc, "java");
    expect(java.authored).toBe([
      'Setlist toAuto = Setlist.named("To Auto")',
      "    .to(FieldPoses.HUB_SHOT)",
      "    .to(FieldPoses.DEPOT, Bias.toward(0.7854, 0.8))",
      "    .to(5.25, 1.125);",
    ].join("\n"));
    expect(java.full).not.toContain("import FieldPoses");
    const python = linkedEmit(doc, "python");
    expect(python.authored).toBe([
      'to_auto = (Setlist.named("To Auto")',
      "    .to(HUB_SHOT)",
      "    .to(DEPOT, Bias.toward(0.7854, 0.8))",
      "    .to(5.25, 1.125))",
    ].join("\n"));
    expect(python.full).toContain("from FieldPoses import DEPOT, HUB_SHOT");
    const cpp = linkedEmit(doc, "cpp");
    expect(cpp.authored).toBe([
      'auto toAuto = tempo::Setlist::named("To Auto");',
      "toAuto.to(FieldPoses::kHubShot);",
      "toAuto.to(FieldPoses::kDepot, tempo::Bias::Toward(0.7854_rad, 0.8_m));",
      "toAuto.to(5.25, 1.125);",
    ].join("\n"));
    expect(cpp.full).toContain('#include "FieldPoses.h"');
    expect(cpp.full).toContain("#include <tempo/Bias.h>");
  });

  it("writes Step.to with the constant for a group member", () => {
    const doc = auto({ kind: "group", id: "g", type: "parallel", children: [LINKED, { kind: "command", id: "c", commandId: "cmd-aim" }] });
    expect(linkedEmit(doc, "java").authored).toContain("Step.to(FieldPoses.HUB_SHOT)");
    expect(linkedEmit(doc, "python").authored).toContain("Step.to(HUB_SHOT)");
    expect(linkedEmit(doc, "cpp").authored).toContain("tempo::Step::to(FieldPoses::kHubShot)");
  });

  it("names the class and package of the waypoints' file", () => {
    const homes: RobotCodeSettings = {
      java: { homes: {
        autos: { path: "frc/robot/autos/TempoPaths.java", kind: "file", scope: "frc.robot.autos" },
        poses: { path: "frc/robot/field/Spots.java", kind: "file", scope: "frc.robot.field" },
      } },
      python: { homes: { autos: { path: "autos/tempo_paths.py", kind: "file" }, poses: { path: "field/Spots.py", kind: "file" } } },
      cpp: { homes: { autos: { path: "autos/TempoPaths.h", kind: "file" }, poses: { path: "field/Spots.h", kind: "file", scope: "field" } } },
    };
    const placed: PoseLibrary = { poses: POSES, destinations: homes };
    const doc = auto(LINKED);
    const java = linkedEmit(doc, "java", placed);
    expect(java.authored).toContain(".to(Spots.HUB_SHOT)");
    expect(java.full).toContain("import frc.robot.field.Spots;");
    expect(linkedEmit(doc, "python", placed).full).toContain("from field.Spots import HUB_SHOT");
    const cpp = linkedEmit(doc, "cpp", placed);
    expect(cpp.authored).toContain("toAuto.to(field::Spots::kHubShot);");
    expect(cpp.full).toContain('#include "field/Spots.h"');
    for (const lang of LANGS) expect(shape(linkedChildren(linkedEmit(doc, lang, placed).authored, lang, doc, placed))).toEqual(shape([LINKED]));
  });

  it("writes the step's own numbers for a waypoint the library lacks and for a landmark", () => {
    const gone: SetlistNode = { ...LINKED, poseId: "pose-gone" };
    const landmark: SetlistNode = { ...LINKED, poseId: "pose-tower" };
    for (const node of [gone, landmark]) {
      expect(linkedEmit(auto(node), "java").authored).toContain(".to(2, 6.5, new Rotation2d(1.5708))");
      expect(linkedEmit(auto(node), "python").full).not.toContain("FieldPoses");
    }
  });

  it.each(LANGS)("reads its own %s back to the same linked steps, and free steps stay free", (lang) => {
    const doc = auto(LINKED, LINKED_BIASED, POINT, POSE);
    const back = linkedChildren(linkedEmit(doc, lang).authored, lang, doc);
    expect(shape(back)).toEqual(shape([LINKED, LINKED_BIASED, POINT, POSE]));
    expect(back.map((node) => node.id)).toEqual(["linked", "linked-biased", "point", "pose"]);
  });

  it("links a step whose code is edited to name a waypoint, and unlinks one edited to numbers", () => {
    const doc = auto(POSE, LINKED);
    const [first, second] = linkedChildren('Setlist toAuto = Setlist.named("To Auto")\n    .to(FieldPoses.DEPOT)\n    .to(2, 6.5, new Rotation2d(1.5708));', "java", doc);
    expect(first).toMatchObject({ kind: "to", x: 0.6, y: 1.2, headingRad: 0, poseId: "pose-depot" });
    expect(second).toMatchObject({ kind: "to", x: 2, y: 6.5, headingRad: 1.5708 });
    expect(second).not.toHaveProperty("poseId");
  });

  it("reads the constant alone or under the poses class, and keeps any other name as robot code", () => {
    expect(linkedChildren('Setlist a = Setlist.named("A")\n    .to(HUB_SHOT);', "java")[0]).toMatchObject({ poseId: "pose-hub" });
    expect(linkedChildren('auto a = tempo::Setlist::named("A");\na.to(kHubShot);', "cpp")[0]).toMatchObject({ poseId: "pose-hub" });
    const other = linkedChildren('Setlist a = Setlist.named("A")\n    .to(FieldConstants.HUB_SHOT);', "java")[0];
    expect(other).toMatchObject({ code: { lang: "java", text: "FieldConstants.HUB_SHOT" } });
    expect(other).not.toHaveProperty("poseId");
    // a landmark is a point with no heading, which no step links to.
    expect(linkedChildren('Setlist a = Setlist.named("A")\n    .to(FieldPoses.TOWER);', "java")[0]).toMatchObject({ code: { text: "FieldPoses.TOWER" } });
  });

  it("writes a linked step's numbers while the waypoints have no file", () => {
    const unplaced: PoseLibrary = { poses: POSES };
    const java = linkedEmit(auto(LINKED), "java", unplaced);
    expect(java.authored).toContain(".to(2, 6.5, new Rotation2d(1.5708))");
    expect(java.full).not.toContain("FieldPoses");
    expect(linkedEmit(auto(LINKED), "python", unplaced).full).not.toContain("HUB_SHOT");
    expect(linkedEmit(auto(LINKED), "cpp", unplaced).full).not.toContain("kHubShot");
    expect(linkedChildren('Setlist a = Setlist.named("A")\n    .to(HUB_SHOT);', "java", EMPTY, unplaced)[0]).not.toHaveProperty("poseId");
  });

  it("follows a renamed waypoint: the constant changes and the link stays", () => {
    const renamed: PoseLibrary = { ...library, poses: POSES.map((pose) => pose.id === "pose-hub" ? { ...pose, name: "Speaker" } : pose) };
    expect(linkedEmit(auto(LINKED), "java", renamed).authored).toContain(".to(FieldPoses.SPEAKER)");
    expect(shape(linkedChildren(".to(FieldPoses.SPEAKER)".replace(/^/, 'Setlist toAuto = Setlist.named("To Auto")\n    ') + ";", "java", auto(LINKED), renamed))).toEqual(shape([LINKED]));
  });
});
