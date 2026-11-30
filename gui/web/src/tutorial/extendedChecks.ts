import { measurement, quantityText, type QuantityText } from "../units/measurements";
import { scopedUnits, type UnitScope } from "../units/preferences";
import { matchesPracticeQuantity, practiceExpression, practiceQuantity } from "./quantities";
import type { LessonStep } from "./lessons";
import type { QuantityEvidence } from "./quantityEvidence";
import type { PathProject } from "../workspace/projectStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore } from "../workspace/projectStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { findNode, type SetlistNode } from "../features/autos/tree";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { usePoseStore } from "../features/poses/poseStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { fieldCornersFromAlign } from "../features/packs/images/fieldCalibration";
import { BUILTIN_FIELD_2026_CORNERS, BUILTIN_FIELD_IMAGE_2026 } from "../features/packs/images/fieldImages";
import { useColorStore } from "../features/colors/colorStore";
import { useKeybindStore } from "../features/keybinds/keybindStore";
import { parseLen, parseMass } from "../units/measurements";
import { definitionStatements } from "../code";
import { NESTED_AUTO_NAME, RETURN_PATH_NAME } from "./practiceWorkspace";
import { autosFileCode } from "../features/sync/syncPayload";
import { liveOn, useCodeSyncStore } from "../features/sync/syncStore";
import { usePackStore } from "../features/packs/packStore";
import { configureCalls, setupReference } from "../features/robotCode/configureCall";
import type { Piece } from "../features/robotCode/destinations";
import { workspaceRobotFiles } from "../features/robotCode/workspaceFiles";
import { controlState } from "./controlState";
import { mode } from "./stepModel";
import { practiceCodeFile, practiceFile, practicePaths, practiceProject, PRACTICE_DEPLOY_PACK } from "./practiceProject";

export interface ExerciseEvidence { exported?: string; imported?: string }
const near = (a: number | null | undefined, b: number, tolerance = 1e-6) => a != null && Math.abs(a - b) < tolerance;

/** Semantic checks read authored values and evidence from the current practice attempt. */
export function extendedIssue(step: LessonStep, path: PathProject, evidence: ExerciseEvidence, quantities: QuantityEvidence = {}): QuantityText | null {
  const projects = useProjectStore.getState();
  const activeAuto = useAutoEditorStore.getState().auto;
  const auto = step.document && activeAuto?.id !== step.document ? projects.autos[step.document] ?? activeAuto : activeAuto;
  const node = auto && step.node ? findNode(auto.root as SetlistNode, step.node) : null;
  const robot = useRobotStore.getState().config;
  const settings = useSettingsStore.getState();
  const target = (id: string, value: number, unit: string, scope: UnitScope = "editor") => quantities[id] ?? practiceQuantity(value, unit, scopedUnits(settings, scope));
  const matches = (actual: number | null | undefined, id: string, value: number, unit: string, scope: UnitScope = "editor") => actual != null
    && matchesPracticeQuantity({ value: actual, unit }, target(id, value, unit, scope));
  const waypoint = path.waypoints[1];
  const binding = useBindingsStore.getState().bindings;
  const collect = binding.commands.find((item) => item.id === "practice-collect");
  const sensor = binding.sensors.find((item) => item.id === "practice-piece");
  const pickup = Object.values(usePoseStore.getState().poses).find((pose) => pose.name === "Pickup");
  const first = projects.paths["tutorial-route"]?.waypoints[1];
  const returning = projects.paths["tutorial-return"]?.waypoints[1];
  const require = (condition: unknown, message: QuantityText) => condition ? null : message;
  switch (step.check) {
    case "review": return null;
    case "java-edit": case "python-edit": case "cpp-edit": {
      const lang = step.check.split("-")[0];
      const x = lang === "java" ? 8.5 : lang === "python" ? 9 : 9.5;
      return require(near(waypoint?.x, x) && near(waypoint?.y, 4) && !useEditorStore.getState().codeBlocked,
        quantityText`Set the X source literal to ${x} in ${lang === "cpp" ? "C++" : lang === "python" ? "Python" : "Java"} Code (${measurement(x, "m")}).`);
    }
    case "repair-code": return require(!useEditorStore.getState().codeBlocked && near(waypoint?.x, 8.5) && near(waypoint?.y, 4), quantityText`Set the X source literal to 8.5 in valid code (${measurement(8.5, "m")}).`);
    case "rotation-edit": return require(path.rotTargets?.some((r) => r.kind === "angle" && r.segment === 1 && near(r.at, 0.5) && matchesPracticeQuantity({ value: r.rad, unit: "rad" }, target("rotation-angle", 45, "deg"))), quantityText`Add an Angle rotation target on the way to Waypoint 1: ${target("rotation-angle", 45, "deg")}, 50% of the way here.`);
    case "code-played": return near(waypoint?.x, 9.5) && near(waypoint?.y, 4) ? extendedIssue({ ...step, check: "rotation-edit" }, path, evidence, quantities) : quantityText`Keep the destination at X ${measurement(9.5, "m")}, Y ${measurement(4, "m")}.`;
    case "auto-path": return require(node?.kind === "composer" && node.composerId === "tutorial-return", `Choose ${RETURN_PATH_NAME} for the final Drive.`);
    case "auto-wait": return require(node?.kind === "wait" && near(node.seconds, 1.5), "Set the sequence Wait to 1.5 seconds.");
    case "auto-command": return require(node?.kind === "command" && node.commandId === "practice-stow" && near(node.estDurationS, 0.8), "Choose Stow with a Preview estimate of 0.8 seconds.");
    case "auto-played": {
      if (!auto || auto.root.type !== "sequence") return "Restore a {group.sequence} root for the auto.";
      const checks = [["auto-path", "practice-return"], ["auto-wait", "practice-wait"], ["auto-command", "practice-run"]] as const;
      for (const [check, node] of checks) { const issue = extendedIssue({ ...step, check, node }, path, evidence, quantities); if (issue) return issue; }
      return require(auto.root.children.map((n) => n.id).join() === "practice-drive,practice-wait,practice-run,practice-return", `Keep Drive, Wait, Run and ${RETURN_PATH_NAME} in sequence order.`);
    }
    case "robot-frame": return require(matches(parseLen(robot.drivetrain.length), "length", 0.7, "m", "robot") && matches(parseMass(robot.mass), "mass", 55, "kg", "robot"), quantityText`Set frame Length to ${target("length", 0.7, "m", "robot")} and Robot mass to ${target("mass", 55, "kg", "robot")}.`);
    case "robot-bumper": return require(matches(parseLen(robot.bumper.front), "bumpers", 0.09, "m", "robot"), quantityText`Set the front bumper thickness to ${target("bumpers", 0.09, "m", "robot")}.`);
    case "robot-limits": return require(matches(settings.maxV, "defaults", 2.5, "m/s", "robot") && typeof settings.autoPathLimits === "object" && !settings.autoPathLimits.maxV, quantityText`Set default Velocity to an entered ${target("defaults", 2.5, "m/s", "robot")} cap.`);
    case "robot-played": {
      for (const check of ["robot-frame", "robot-bumper", "robot-limits"] as const) { const issue = extendedIssue({ ...step, check }, path, evidence, quantities); if (issue) return issue; }
      return require(robot.drivetrainType === "swerve" && path.robotLimits, "Use Swerve and restore Use robot defaults on the path.");
    }
    case "avoid-zone": return require(path.avoidZones?.some((z) => z.kind === "rect" && matches(z.minX, "avoid-min-x", 14, "m") && matches(z.maxX, "avoid-max-x", 15, "m") && matches(z.minY, "avoid-min-y", 1, "m") && matches(z.maxY, "avoid-max-y", 2, "m")), quantityText`Add an Avoid rectangle with X ${target("avoid-min-x", 14, "m")} to ${target("avoid-max-x", 15, "m")} and Y ${target("avoid-min-y", 1, "m")} to ${target("avoid-max-y", 2, "m")}.`);
    case "crossing-played": return require(waypoint?.crossings?.some((c) => c.terrainId === "bumpLeft" && !c.target && c.allowanceM === 0), "Add bumpLeft on the way to Waypoint 1 with Automatic target and zero depth.");
    case "pack-edit": { const pack = usePackEditorStore.getState(); return require(/name\s*=\s*"Practice field"/.test(pack.toml) && pack.derivedToml === pack.toml && !pack.parseError, "Set the pack name to Practice field and wait for a valid parse."); }
    case "backdrop": {
      const p = usePackEditorStore.getState(), size = BUILTIN_FIELD_2026_CORNERS;
      const corners = p.fieldImage && fieldCornersFromAlign(p.fieldImage.align, size.imgW, size.imgH, path.fieldLen, path.fieldWid);
      // the alignment is stored to 0.1 mm and the edge inputs show whole pixels, so the edge reads within half a pixel.
      return require(p.fieldImage?.dataUrl === BUILTIN_FIELD_IMAGE_2026 && corners && near(corners.left, 10, 0.5), "Use the practice image and set its field-left edge to 10 pixels.");
    }
    case "red-origin": return require(path.origin === "red", "Select Red as the path's authored alliance.");
    case "mirror-played": return require(path.origin === "red" && near(path.waypoints[0]?.y, path.fieldWid - 3)
      && near(waypoint?.x, 8) && near(waypoint?.y, path.fieldWid - 4), "Keep Red selected and mirror the seed path left/right once.");
    case "neutral-origin": return require(path.origin === "neutral", "Choose Neutral in Alliance.");
    case "reset-off": return require(path.resetOdometry === false, "Turn Reset odometry off.");
    case "save-pose": return require(pickup && waypoint?.poseId === pickup.id, "Save the destination as a waypoint named Pickup.");
    case "link-pose": return require(pickup && first?.poseId === pickup.id && waypoint?.poseId === pickup.id, "Link both path destinations to Pickup.");
    case "move-pose": return require(pickup && matches(pickup.x, "move", 8.5, "m") && matches(first?.x, "move", 8.5, "m") && matches(returning?.x, "move", 8.5, "m"), quantityText`Move Pickup to X ${target("move", 8.5, "m")} and keep both path links.`);
    case "unlink-pose": case "pose-played": return require(pickup && first?.poseId === pickup.id && matches(first?.x, "move", 8.5, "m") && !waypoint?.poseId && matches(waypoint?.x, "independent-x", 9, "m") && near(waypoint?.y, 4), quantityText`Keep Pickup at X ${target("move", 8.5, "m")}, Y ${measurement(4, "m")}; unlink ${RETURN_PATH_NAME}'s finish and place it at X ${target("independent-x", 9, "m")}, Y ${measurement(4, "m")}.`);
    case "parallel-group": case "race-group": case "deadline-group": {
      const type = step.check.split("-")[0];
      return require(node?.kind === "group" && node.type === type && node.children.length === 2
        && (type !== "deadline" || node.children[0].id === "group-wait"), `Choose {group.${type}}${type === "deadline" ? " with Wait 1 s as leader" : ""} for the two-member group.`);
    }
    case "sensor-check": return require(node?.kind === "check" && node.condition.kind === "sensor" && node.condition.sensorId === "practice-piece" && node.yes?.kind === "command" && node.yes.commandId === "practice-collect" && node.no === null, "Choose Has piece, Collect on {check.yes}, and leave {check.no} empty.");
    case "nested-auto": return require(node?.kind === "setlist" && node.setlistId === "tutorial-nested", `Choose ${NESTED_AUTO_NAME} as the nested auto.`);
    case "hook-played": return require(node?.kind === "composer" && node.commands?.some((c) => c.commandId === "practice-collect" && c.leg === "practice-destination" && c.phase === "at" && c.at?.kind === "progress" && near(c.at.fraction, 0.5)), "Add Collect at waypoint 1, {at.progress} 50%.");
    case "command-link": return require(collect?.codeRefs.java === "collectPiece", "Set Collect's Code name to collectPiece.");
    case "sensor-link": return require(sensor?.codeRefs.java === "hasPiece()", "Set Has piece's Code name to hasPiece().");
    case "extension-effect": return require(collect?.effect.kind === "set" && collect.effect.target && "inline" in collect.effect.target && matches(collect.effect.target.inline.frontM, "front-extension", 0.2, "m"), quantityText`Choose Extend with a custom front extension of ${target("front-extension", 0.2, "m")}.`);
    case "drive-until": case "drive-limit": {
      const whole = node?.kind === "composer" ? (node.commands ?? []).filter((c) => c.leg == null) : [];
      const until = whole.some((c) => c.phase === "endWhen" && c.untilSensor === "practice-piece");
      if (step.check === "drive-until") return require(until, "On drive step 1, set {end.until} to Has piece.");
      return require(until && whole.some((c) => c.phase === "giveUpAfter" && near(c.seconds, 8)), "Set the drive's {end.limit} to 8 seconds.");
    }
    case "failure-policy": {
      const whole = node?.kind === "composer" ? (node.commands ?? []).filter((c) => c.leg == null) : [];
      return require(whole.some((c) => c.phase === "endWhen" && c.untilSensor === "practice-piece")
        && whole.some((c) => c.phase === "giveUpAfter" && near(c.seconds, 8))
        && whole.some((c) => c.phase === "onFailure" && c.commandId === "practice-stow"), "On the drive, set {end.until} Has piece, {end.limit} 8 s and {end.fallback} Stow.");
    }
    case "finish-moving": return require(matches(waypoint?.endVel, "end-speed", 2, "m/s") && matches(waypoint?.tolerance?.transM, "translation", 0.1, "m") && matchesPracticeQuantity(waypoint?.tolerance && { value: waypoint.tolerance.rotRad, unit: "rad" }, target("rotation", 5, "deg")), quantityText`Set {arrival.finish} ${target("end-speed", 2, "m/s")} and tolerance ${target("translation", 0.1, "m")} / ${target("rotation", 5, "deg")}.`);
    case "actions-played": return extendedIssue({ ...step, check: "finish-moving" }, path, evidence, quantities);
    case "home-folder": return require(projects.folders.paths.includes("Practice"), "Create a Paths folder named Practice.");
    case "workspace-roundtrip": return require(evidence.exported && evidence.exported === evidence.imported, "Export this practice workspace and import the same downloaded JSON.");
    case "code-name": return require(path.codeName === "pickupRoute" && !useEditorStore.getState().codeBlocked, "Rename the generated Java variable to pickupRoute.");
    case "numeric-expression": {
      const { quantity } = practiceExpression([measurement(4, "m/s"), " - ", measurement(0.5, "m/s")], "m/s", settings);
      return require(matchesPracticeQuantity({ value: path.maxV, unit: "m/s" }, quantity), quantityText`Set the path's default Velocity to ${quantity}.`);
    }
    case "keyboard-edit": return require(useEditorStore.getState().historyAction?.kind === "redo" && useEditorStore.getState().editKey?.startsWith("nudge-"), "Nudge the selected waypoint, then use document Undo and Redo.");
    case "timeline-inspect": return null;
    case "color-theme": return require(useColorStore.getState().active === "highContrast", "Choose the High contrast color preset.");
    case "keybind": return require(useKeybindStore.getState().overrides["field.fit"]?.[1]?.toLowerCase() === "ctrl+alt+f", "Add Ctrl+Alt+F as Fit field or route's second chord.");
    case "folder-chosen": case "drive-connected": case "setup-file": case "autos-file": case "poses-file": case "files-written": case "file-changed": case "already-in":
    case "write-from-code": case "robot-mass": case "mass-in-code": case "pack-copied": case "read-back":
    case "sync-connected": case "live-written": return projectIssue(step);
    default: return null;
  }
}

/**
 * The file a piece of generated code is written to, as the practice project
 * holds it at the last read; undefined while the piece has no file or the
 * file is missing. The practice project is Java, so the Java homes name it.
 */
function homeText(piece: Piece): string | undefined {
  const home = useSettingsStore.getState().robotCode.java.homes[piece];
  return home && practiceProject.getState().files[practiceCodeFile(home.path)];
}

/** Statements by symbol, whitespace removed, of the autos' file; empty while it is missing. */
function autosStatements(): ReadonlyMap<string, string> {
  const text = homeText("autos");
  return text === undefined ? new Map() : definitionStatements(text, "java");
}

/** What the workspace writes now for one path, keyed as the files key it. */
function generatedPath(id: string): { symbol: string; statement: string } | null {
  try {
    const payload = autosFileCode("java");
    const symbol = payload.pathLinks?.find((link) => link.id === id)?.symbol;
    const statement = symbol && definitionStatements(payload.body, "java").get(symbol);
    return symbol && statement ? { symbol, statement } : null;
  } catch { return null; }
}

const codeShown = (document: string) => {
  const screen = useEditorStore.getState().screen;
  return screen.view === "path" && screen.id === document && controlState(mode("code"))?.active === true;
};

const bare = (text: string) => text.replace(/\s/g, "");

/** Checks read the practice project's files as last read. */
function projectIssue(step: LessonStep): QuantityText | null {
  const project = practiceProject.getState();
  if (project.error) return "The practice project cannot be read: " + project.error;
  if (!project.folder || !project.read) return "Preparing the practice robot project…";
  const settings = useSettingsStore.getState(), robot = useRobotStore.getState().config;
  const paths = practicePaths(project.folder);
  const require = (condition: unknown, message: QuantityText) => condition ? null : message;
  const drivetrain = project.files[practiceFile("Drivetrain.java")] ?? "";
  const route = generatedPath("tutorial-route");
  const routeFile = route && autosStatements().get(route.symbol);
  switch (step.check) {
    case "folder-chosen": return require(settings.codebaseDir === paths.robot && drivetrain, "Click Choose and select the PracticeRobot folder.");
    case "setup-file": return require(homeText("setup") !== undefined, "Click Create a file for the robot config.");
    case "autos-file": return require(homeText("autos") !== undefined, "Click Create a file for the autos and paths.");
    case "poses-file": return require(homeText("poses") !== undefined, "Click Create a file for the waypoints.");
    case "drive-connected":
      // a config with no file is named by its bare member, which is not yet the call the lesson copies.
      return require(homeText("setup") !== undefined
        && configureCalls(drivetrain, "java", setupReference("java", settings.robotCode.java)).some((call) => call.config.kind === "gui"),
        "Paste the copied call into Drivetrain.java and save the file.");
    case "files-written": {
      const setup = workspaceRobotFiles().files.find((file) => file.id === "setup");
      const written = homeText("setup");
      return require(setup && written !== undefined && bare(written) === bare(setup.text) && route && routeFile === route.statement,
        "Click Write to put the waiting changes into {file:setup} and {file:autos}.");
    }
    case "file-changed": return require(codeShown("tutorial-route") && route && routeFile && routeFile !== route.statement,
      "Move the waypoint, then open Code: the path no longer matches the file.");
    case "already-in": {
      const back = generatedPath("tutorial-return");
      return require(codeShown("tutorial-return") && back && autosStatements().get(back.symbol) === back.statement,
        `Open ${RETURN_PATH_NAME}'s Code; the file already holds this path.`);
    }
    case "write-from-code": return require(route && routeFile === route.statement, "Click Write on the Code tab to update the file.");
    case "robot-mass": return require(near(parseMass(robot.mass), 60, 0.01), "Enter 60 kg in Robot mass on the Robot screen.");
    case "mass-in-code": return require(useEditorStore.getState().screen.view === "code" && near(parseMass(robot.mass), 60, 0.01),
      "Open Code and click {file:setup}; its config has the new mass.");
    case "pack-copied": return require(project.deployPack !== null && project.deployPack === usePackStore.getState().getActivePackToml(),
      `Copy the field; ${PRACTICE_DEPLOY_PACK} then holds it.`);
    case "read-back": {
      const x = useProjectStore.getState().paths["tutorial-route"]?.waypoints[1]?.x;
      return require(routeFile !== undefined && /\.to\(\s*9\.5\s*,/.test(routeFile ?? "") && near(x, 9.5, 1e-6),
        "In {file:autos}, change the first .to(...) X to 9.5 and save the file.");
    }
    case "sync-connected": case "live-written": {
      const connected = liveOn(useCodeSyncStore.getState(), "autos");
      const written = route && routeFile === route.statement;
      if (step.check === "sync-connected") return require(connected && written, "Turn on Live update for {file:autos}.");
      const x = useProjectStore.getState().paths["tutorial-route"]?.waypoints[1]?.x;
      return require(connected && written && near(x, 9, 0.02) && /\.to\(\s*9(?:\.0+)?\s*,/.test(routeFile ?? ""),
        "Move the waypoint to X 9; Live update writes {file:autos}.");
    }
    default: return null;
  }
}
