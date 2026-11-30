import { useEditorStore } from "../features/paths/pathEditorStore";
import type { LessonStep } from "./lessons";
import { card, homeTab, label, nav } from "./stepModel";
import { useSettingsStore } from "../features/settings/settingsStore";
import { PRACTICE_AUTO_NAME, RETURN_PATH_NAME } from "./practiceWorkspace";

export function visible(element: Element): boolean {
  const rect = element.getBoundingClientRect();
  if (!rect.width || !rect.height) return false;
  for (let parent: Element | null = element; parent; parent = parent.parentElement) {
    const style = getComputedStyle(parent);
    if (parent.hasAttribute("hidden") || style.display === "none" || style.visibility === "hidden") return false;
  }
  return true;
}
export const findControl = (selector: string): HTMLElement | null => [...document.querySelectorAll<HTMLElement>(selector)].find(visible) ?? null;
export interface ActiveControl { element: HTMLElement | null; goal: string; recovery: boolean }

/** Missing context is another learner action; resolving a target never navigates. */
export function resolveControl(step: LessonStep): ActiveControl {
  const recovery = (target: string, goal: string): ActiveControl => ({ element: findControl(target), goal, recovery: true });
  const screen = useEditorStore.getState().screen;
  const view = step.screen ?? "path";
  const settings = findControl(".app-settings-panel");
  const modalClose = findControl(label("Close"));
  // the code's language is the robot project's, set in Settings > Robot code.
  if (step.action.kind !== "wrap" && step.language && useSettingsStore.getState().defaultLang !== step.language) {
    const name = step.language === "java" ? "Java" : step.language === "cpp" ? "C++" : "Python";
    const choice = `[aria-label="Robot code language"] [data-value="${step.language}"]`;
    if (findControl(choice)) return recovery(choice, `Click ${name} in Language.`);
    return settings ? recovery('[role="tab"][data-value="robot-code"]', "Click Robot code.") : recovery(nav("settings"), "Click Settings.");
  }
  if (settings && (view !== "settings" || step.action.kind === "wrap") && modalClose) return recovery(label("Close"), "Close Settings.");
  if (step.action.kind === "wrap") return { element: findControl(step.target), goal: step.goal, recovery: false };
  // the bottom nav and the Settings button show on every screen.
  if (step.target.startsWith("[data-nav=")) return { element: findControl(step.target), goal: step.goal, recovery: false };
  const library = ["commands", "sensors", "extensions"];
  const sameView = screen.view === view || view === "settings"
    || library.includes(screen.view) && library.includes(view);
  // a step that names no document runs on any document of its kind, such as
  // Copy field to robot project on whichever pack the Field tab opened.
  const sameDocument = step.document ? "id" in screen && screen.id === step.document : true;
  if (!sameView || !sameDocument) {
    // another pack is open: the header's quick switch opens the practice pack.
    if (view === "packs" && screen.view === "packs" && step.document) {
      const item = `[data-switch-item="${step.document}"]`;
      return findControl(item) ? recovery(item, "Open the REBUILT practice pack.") : recovery("[data-doc-switch]", "Click the game pack name.");
    }
    // a path or auto opens from its card on Home; every other screen has a tab.
    if (view === "path" || view === "auto" || view === "home") {
      if (screen.view !== "home") return recovery(homeTab, "Click Home.");
      return recovery(card(step.document ?? "tutorial-route"), `Open ${view === "auto" ? PRACTICE_AUTO_NAME : step.document === "tutorial-return" ? RETURN_PATH_NAME : "the practice path"}.`);
    }
    const names: Record<string, string> = { robot: "Robot", code: "Code", packs: "Field", poses: "Waypoints", commands: "Library", sensors: "Library" };
    return recovery(nav(library.includes(view) ? "library" : view), `Click ${names[view]}.`);
  }
  // the Library shows one of its tabs at a time.
  if (library.includes(view) && view !== screen.view) {
    return recovery(`[aria-label="Library"] [role="tab"][data-value="${view}"]`, `Click ${view === "sensors" ? "Sensors" : "Commands"}.`);
  }
  if (view === "settings" && !settings) return recovery(nav("settings"), "Click Settings.");
  for (const access of step.access ?? []) {
    if (!findControl(access.ready)) return recovery(access.target, access.goal);
  }
  const target = findControl(step.target);
  if (target) return { element: target, goal: step.goal, recovery: false };
  const entry = findControl('[data-entry-selected="true"][aria-expanded="false"]');
  if (entry) return recovery('[data-entry-selected="true"][aria-expanded="false"]', `Click ${entry.getAttribute("aria-label") ?? "the selected entry"}.`);
  return { element: null, goal: step.goal, recovery: false };
}

export function scrollControl(element: HTMLElement): void {
  const rect = element.getBoundingClientRect();
  let clipped = rect.top < 48 || rect.bottom > innerHeight - 8 || rect.left < 0 || rect.right > innerWidth;
  // under 900px the coach is docked along the bottom and cannot move beside a control it covers.
  const coach = innerWidth < 900 ? document.querySelector(".tutorial-coach")?.getBoundingClientRect() : undefined;
  if (coach && rect.bottom > coach.top && rect.top < coach.bottom && rect.right > coach.left && rect.left < coach.right) clipped = true;
  for (let parent = element.parentElement; parent; parent = parent.parentElement) {
    const style = getComputedStyle(parent), bounds = parent.getBoundingClientRect();
    if (/(auto|scroll|hidden)/.test(style.overflowY) && (rect.top < bounds.top || rect.bottom > bounds.bottom)) clipped = true;
    // a wide row, such as the step graph, scrolls sideways.
    if (/(auto|scroll|hidden)/.test(style.overflowX) && (rect.left < bounds.left || rect.right > bounds.right)) clipped = true;
  }
  if (clipped) element.scrollIntoView({ block: "center", inline: "nearest", behavior: "instant" });
}

/** Show me highlights each recovery control before clicking it. It never edits authored values. */
export async function revealControl(step: LessonStep, highlight: (control: ActiveControl) => void, signal: AbortSignal): Promise<void> {
  const deadline = performance.now() + 8000;
  while (!signal.aborted && performance.now() < deadline) {
    const control = resolveControl(step);
    if (!control.element) { await new Promise((resolve) => setTimeout(resolve, 80)); continue; }
    scrollControl(control.element); highlight(control);
    await new Promise((resolve) => setTimeout(resolve, 500));
    if (signal.aborted) return;
    if (!control.recovery) {
      const row = control.element.matches("[data-row-label], .step__row")
        ? control.element.closest<HTMLElement>('[role="option"], [role="treeitem"]') : null;
      (row ?? control.element).focus({ preventScroll: true }); return;
    }
    control.element.click();
    await new Promise<void>((resolve) => requestAnimationFrame(() => resolve()));
  }
  if (!signal.aborted) throw new Error("Control unavailable. Back retraces the lesson; Reset restores its starting workspace.");
}
