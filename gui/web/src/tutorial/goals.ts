import { progressTime } from "../planner/commandTiming";
import { useCodeScreenStore } from "../features/robotCode/codeScreenStore";
import { useAppUiStore } from "../app/appUiStore";
import { headingTargets } from "../features/paths/rotationLocks";
import { matchesPracticeQuantity } from "./quantities";
import { stepInUnits } from "./stepModel";
import type { LessonStep } from "./lessons";
import type { PathProject } from "../workspace/projectStore";
import type { PlanResult } from "../planner/types";
import { selectPathItem, useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { usePoseStore } from "../features/poses/poseStore";
import { parseLen } from "../units/measurements";
import { useRobotStore } from "../features/robot/robotStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { findNode, type SetlistNode } from "../features/autos/tree";
import { controlState, practiceViews, type ControlState } from "./controlState";
import { buildPathTimeline } from "../features/autos/playbackTimeline";
import { practiceState } from "./signals";

/** Playback waits only for the part of the route that demonstrates the step. */
export function playbackTarget(step: LessonStep, plan: PlanResult, waypoints = useEditorStore.getState().waypoints): number | null {
  if (["event-played", "after-played"].includes(step.check)) {
    const name = step.check === "event-played" ? "Collect" : "Stow";
    return buildPathTimeline(plan, waypoints).commands.find((command) => "name" in command.command && command.command.name === name)?.startS ?? plan.duration;
  }
  if (["through-played", "through-slow-played", "through-fast-played", "stop-played", "wait-played"].includes(step.check))
    return (step.check === "wait-played" ? plan.waypointDepartures?.[1] : plan.waypointTimes?.[1]) ?? plan.duration;
  if (step.check === "heading-played") return plan.waypointTimes?.[1] ?? plan.duration;
  // the lesson's rotation target sits halfway along the leg's path.
  if (step.check === "code-played") return progressTime(plan, 0, plan.waypointTimes?.[1] ?? plan.duration, 0.5);
  return null;
}

/** Unfinished text cannot satisfy a goal using the last committed value. */
export function entrySatisfied(step: LessonStep, control?: ControlState): boolean {
  const action = stepInUnits(step, useSettingsStore.getState()).action;
  if (action.kind === "replace") return control === undefined || typeof control.value === "string" && new RegExp(action.result, "m").test(control.value);
  if (action.kind !== "type" || !control) return true;
  if (control.draft != null && control.draft !== action.value) return false;
  if (action.quantity && control.quantity !== undefined) return matchesPracticeQuantity(control.quantity, action.quantity);
  return control.matches?.(action.value) ?? String(control.value) === action.value;
}

export function goalSatisfied(lesson: string, step: LessonStep, path: PathProject): boolean {
  step = stepInUnits(step, useSettingsStore.getState());
  const editor = useEditorStore.getState(), screen = editor.screen;
  const auto = useAutoEditorStore.getState();
  const documentCurrent = !step.document || (step.screen === "auto" ? auto.auto?.id
    : step.screen === "packs" ? usePackEditorStore.getState().id : editor.pathId) === step.document;
  const controlFor = (selector: string) => documentCurrent ? controlState(selector) : undefined;
  if (!entrySatisfied(step, controlFor(step.target))) return false;
  // a drag counts once the pointer lets go, so the step does not move on mid-drag.
  if (step.action.kind === "drag" && editor._gesture) return false;
  const views = practiceViews.getState();
  const home = views.home as { pending?: string; draftName?: string } | undefined;
  if (step.check === "select-leg") return editor.pathId === path.id && editor.selected === 1;
  if (step.selection !== undefined) return editor.pathId === path.id && editor.selected === step.selection && !!path.waypoints[step.selection];
  if (step.check !== "action") return true;
  if (step.choice) {
    const state = controlFor(step.choice.target);
    if (step.choice.menu && state?.open) return true;
    if (step.choice.value === "__new") return !!path.waypoints[1]?.poseId;
    return !!state && state.value === step.choice.value && !state.open;
  }
  if (step.action.kind === "replace") return !editor.codeBlocked;
  if (step.id === "folder-name") return home?.draftName === "Practice";
  if (step.action.kind === "type") {
    const { quantity } = step.action;
    const matches = (value: number, unit: string) => !!quantity && matchesPracticeQuantity({ value, unit }, quantity);
    if (lesson === "draw-route" && step.id === "place-x") return matches(path.waypoints[2]?.x, "m");
    if (lesson === "heading-and-aim" && ["aim-x", "aim-y"].includes(step.id)) {
      const heading = path.waypoints[1].heading;
      return typeof heading === "object" && "facePoint" in heading && matches(step.id === "aim-x" ? heading.facePoint.x : heading.facePoint.y, "m");
    }
    if (lesson === "robot-settings" && step.id === "length") return matches(parseLen(useRobotStore.getState().config.drivetrain.length), "m");

    const control = controlFor(step.target), text = step.action.value;
    if (step.action.quantity && control?.quantity !== undefined) return matchesPracticeQuantity(control.quantity, step.action.quantity);
    if (control) return control.matches?.(text) ?? String(control.value).trim() === text;
    return false;
  }
  if (step.action.kind === "download") return !!practiceState.getState().exported;
  const card = /card-([^"\]]+)/.exec(step.target)?.[1] ?? /data-switch-item="([^"]+)"/.exec(step.target)?.[1];
  if (card) return "id" in screen && screen.id === card;
  const nav = /data-nav="([^"]+)"/.exec(step.target)?.[1];
  if (nav) {
    const settingsOpen = useAppUiStore.getState().settingsOpen;
    if (nav === "settings") return settingsOpen;
    // a tab is reached once its screen shows with Settings closed.
    const views: Record<string, readonly string[]> = { paths: ["path"], autos: ["auto"], library: ["commands", "sensors"] };
    return !settingsOpen && (views[nav] ?? [nav]).includes(screen.view);
  }
  // the Code screen's panel tabs: Code, Activity and Checks.
  const codeTab = /^\[role="tab"\]\[data-value="(files|activity|checks)"\]$/.exec(step.target)?.[1];
  if (codeTab && step.screen === "code") return screen.view === "code" && useCodeScreenStore.getState().tab === codeTab;
  // the Library screen's tabs: Commands and Sensors.
  const libraryTab = /^\[aria-label="Library"\] \[role="tab"\]\[data-value="(commands|sensors)"\]$/.exec(step.target)?.[1];
  if (libraryTab) return screen.view === libraryTab;
  const node = /data-testid="step-([^"]+)"/.exec(step.target)?.[1];
  if (node) return auto.auto?.id === step.document && auto.selectedNodeId === node;
  if (!documentCurrent) return false;
  if (step.target.includes('aria-label="Close"')) return !useAppUiStore.getState().settingsOpen;
  if (step.target.includes('data-tutorial="robot-setup-code"')) return screen.view === "code";
  if (step.id === "tool-waypoint") return editor.tool === "waypoint";
  if (step.id === "tool-select") return editor.tool === "select";
  if (step.id === "overlays-off" || step.id === "overlays-on") return useSettingsStore.getState().showFieldOverlays === (step.id === "overlays-on");
  if (step.id === "mirror") return Math.abs(path.waypoints[1].y - (path.fieldWid - 4)) < 1e-6;
  if (step.id === "zoom") return Number(views.fieldZoom) > 1;
  if (step.id === "close-rotation") return selectPathItem(editor) == null;
  if (step.id === "rotation") return headingTargets(path.rotTargets ?? []).length > 0;
  if (step.id === "crossing") return !!path.waypoints[1]?.crossings?.length;
  if (step.id === "backdrop") return views.packBackdrop === true;
  if (step.id === "avoid") return editor.tool === "avoid" || (path.avoidZones?.length ?? 0) > 0;
  if (step.id === "place-avoid") return (path.avoidZones?.length ?? 0) > 0;
  if (step.id === "organize") return home?.pending === "new-folder";
  if (step.target.includes('data-tutorial="path-done"')) return screen.view === "auto" && auto.selectedNodeId === step.node && auto.editingStepId === null;
  const codeSection = /data-code-section="([^"]+)"/.exec(step.target)?.[1];
  if (codeSection) return screen.view === "code" && screen.id === codeSection;
  if (step.id === "second-chord") return views.keybindRecording != null;
  if (/aria-label="Edit [^"]*"/.test(step.target)) return Object.entries(views).some(([key, value]) => key.startsWith("inlineEdit:") && value === true);
  if (step.id === "nudge") return Math.abs(path.waypoints[1].x - 8) > 0.001;
  if (step.id === "undo") return editor.historyAction?.kind === "undo" && Math.abs(path.waypoints[1].x - 8) < 0.001;
  if (step.id === "collect" && lesson === "events-and-hooks") {
    const item = selectPathItem(editor);
    return item?.kind === "command" && item.eventId === "practice-collect";
  }
  if (step.id === "add-command") return (path.waypoints[1]?.events?.length ?? 0) >= 2;
  if (["collect", "collect-again", "piece"].includes(step.id) && lesson === "robot-actions")
    return "id" in screen && screen.id === (step.id === "piece" ? "practice-piece" : "practice-collect");
  if (step.id === "pickup") return usePoseStore.getState().poses[usePoseEditorStore.getState().selectedId ?? ""]?.name === "Pickup";
  if (step.id === "hook") {
    const drive = auto.auto && findNode(auto.auto.root as SetlistNode, "practice-drive");
    return drive?.kind === "composer" && !!drive.commands?.length;
  }
  const control = controlState(step.target);
  return control?.active === true || control?.open === true;
}
