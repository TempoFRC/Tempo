// the Waypoints screen: saved waypoints and landmarks, named field positions
// that save as they change and update every path using them. It fills the
// path and auto editors' layout: the header, the field with its tool bar at
// the top and the view controls at the bottom right, and the panel with the
// list and details under Properties and the generated file under Code.
import { useEffect, useMemo, useRef, useState } from "react";
import { EditorShell, useEditorMode } from "../../app/EditorShell";
import { EditorHeader } from "../../components/layout/EditorHeader";
import { PoseCanvas, type UseRoute } from "../../canvas/PoseCanvas";
import type { FieldViewSession } from "../../canvas/view/useFieldView";
import { useSettingsStore } from "../settings/settingsStore";
import { nudgeAmount, nudgeTarget } from "../../units/measurements";
import { usePoseStore, usesOfPose } from "./poseStore";
import { usePoseEditorStore } from "./poseEditorStore";
import { PosePanel } from "./PosePanel";
import { PoseCodeView } from "./PoseCodeMode";
import { PoseToolbar } from "./PoseToolbar";
import { poseGestureOpen, redoPose, trackPoseHistory, undoPose } from "./poseHistory";
import { commandIn } from "../keybinds/keybindStore";
import { useProjectStore } from "../../workspace/projectStore";
import { useHomePreviewPlans } from "../home/useHomePreviewPlans";
import type { HomePreview } from "../home/homePreview";
import type { Lang } from "../../planner/types";
import "./posesScreen.css";

const NUDGES: Record<string, [number, number, boolean]> = {
  "waypoints.nudgeLeft": [-1, 0, false], "waypoints.nudgeRight": [1, 0, false],
  "waypoints.nudgeUp": [0, 1, false], "waypoints.nudgeDown": [0, -1, false],
  "waypoints.nudgeLeftFar": [-1, 0, true], "waypoints.nudgeRightFar": [1, 0, true],
  "waypoints.nudgeUpFar": [0, 1, true], "waypoints.nudgeDownFar": [0, -1, true],
};


/** the Waypoints command a key press runs, or null when it runs none. */
export function poseCommand(e: KeyboardEvent): string | null {
  const command = commandIn(e, "waypoints");
  return command?.startsWith("waypoints.") ? command : null;
}

/** Undo or Redo when a key press on the Waypoints page runs one. */
export function poseHistoryCommand(e: KeyboardEvent): "undo" | "redo" | null {
  const command = commandIn(e, "waypoints");
  return command === "undo" || command === "redo" ? command : null;
}

const NO_PREVIEWS: ReadonlyMap<string, HomePreview> = new Map();

/** the planned routes of the paths using entry `id`, or their waypoints joined while a plan is missing. */
function useUseRoutes(id: string | null, on: boolean): readonly UseRoute[] {
  const paths = useProjectStore((s) => s.paths);
  const previews = useMemo(() => {
    if (!id || !on) return NO_PREVIEWS;
    return new Map(usesOfPose(paths, id).map((use): [string, HomePreview] => [use.id, { routes: [{ path: paths[use.id] }] }]));
  }, [paths, id, on]);
  const planned = useHomePreviewPlans(previews);
  return useMemo(() => [...planned.values()].flatMap((routes) => routes.map((route): UseRoute => {
    const samples = route.samples;
    if (samples && samples.length >= 10 && samples.length % 5 === 0) {
      const line: [number, number][] = [];
      for (let i = 0; i < samples.length; i += 5) line.push([samples[i + 1], samples[i + 2]]);
      return line;
    }
    return route.waypoints.map((waypoint): [number, number] => [waypoint.x, waypoint.y]);
  })), [planned]);
}

export function PosesScreen() {
  const [mode, setMode, codeRequest] = useEditorMode("poses");
  const [query, setQuery] = useState("");
  const defaultLang = useSettingsStore((s) => s.defaultLang);
  const [lang, setLang] = useState<Lang>(defaultLang);
  const poses = usePoseStore((s) => s.poses);
  const selectedId = usePoseEditorStore((s) => s.selectedId);
  const tool = usePoseEditorStore((s) => s.tool);
  const showUses = usePoseEditorStore((s) => s.showUses);
  const session = useRef<FieldViewSession>({});
  const uses = useUseRoutes(selectedId, showUses);

  useEffect(() => trackPoseHistory(), []);
  // a tool is a field action; it goes back to Select when the screen closes.
  useEffect(() => () => usePoseEditorStore.getState().setTool("select"), []);

  // keyboard: the Waypoints commands nudge the selected entry, delete it,
  // deselect, undo and redo. Never while typing in a field, where Undo is the
  // field's own, and never with an arrow a focused button or radio takes.
  // In the generated file, where arrows scroll it, only Undo and Redo apply.
  useEffect(() => {
    // the exact place the last nudge aimed the selected entry at (nudgeTarget).
    let lastNudge: { id: string; x: number; y: number } | null = null;
    const onKey = (e: KeyboardEvent) => {
      const el = e.target instanceof HTMLElement ? e.target : null;
      const tag = el?.tagName;
      if (e.defaultPrevented || tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || el?.closest?.('[role="combobox"]') != null || el?.isContentEditable === true) return;
      if (el?.closest('button, [role="radio"]') && e.key.startsWith("Arrow")) return;
      const history = poseHistoryCommand(e);
      if (history) {
        e.preventDefault();
        if (!poseGestureOpen()) (history === "undo" ? undoPose : redoPose)();
        return;
      }
      const command = poseCommand(e);
      if (!command || el?.closest("[data-pose-code]")) return;
      const view = usePoseEditorStore.getState();
      const store = usePoseStore.getState();
      const id = view.selectedId;
      if (command === "waypoints.deselect") {
        // Escape puts a placing tool down before it clears the selection.
        if (view.tool !== "select") view.setTool("select"); else view.select(null);
        return;
      }
      if (!id || !store.poses[id]) return;
      if (command === "waypoints.delete") {
        e.preventDefault();
        // from a focused row, focus goes on to the next row, or the one before when it was the last.
        const row = el?.getAttribute("role") === "option" && el.dataset.poseId === id ? el : null;
        const rows = row ? [...row.closest('[role="listbox"]')!.querySelectorAll<HTMLElement>('[role="option"]')] : [];
        const at = row ? rows.indexOf(row) : -1;
        const neighbor = row ? rows[at + 1] ?? rows[at - 1] : null;
        store.deletePose(id); view.select(null);
        neighbor?.focus();
        return;
      }
      const nudge = NUDGES[command];
      if (nudge) {
        e.preventDefault();
        const [dx, dy, coarse] = nudge;
        const step = nudgeAmount(useSettingsStore.getState().units, coarse);
        const pose = store.poses[id];
        const last = lastNudge?.id === id ? lastNudge : null;
        const nx = nudgeTarget(pose.x, dx * step, last?.x), ny = nudgeTarget(pose.y, dy * step, last?.y);
        lastNudge = { id, x: nx.exact, y: ny.exact };
        store.updatePose(id, { x: pose.x + nx.delta, y: pose.y + ny.delta });
      }
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, []);

  // picking an entry on the field or placing one shows it in Properties.
  useEffect(() => { if (selectedId) setMode("list"); }, [selectedId, setMode]);

  const header = useMemo(() => <EditorHeader title="Waypoints" status="All changes saved" />, []);
  const properties = useMemo(() => <PosePanel query={query} onQueryChange={setQuery} lang={lang} />, [query, lang]);
  const code = useMemo(() => <PoseCodeView lang={lang} onLang={setLang} selectedId={selectedId} />, [lang, selectedId]);
  const canvas = useMemo(() => <div data-testid="poses-canvas" className="pose-stage" data-tool={tool}>
    <PoseCanvas uses={uses} session={session.current} />
  </div>, [uses, tool]);
  const overlay = useMemo(() => <PoseToolbar />, []);

  return (
    <main className="poses-screen" data-pose-selected={selectedId && poses[selectedId] ? "true" : "false"}>
      <EditorShell layoutKey="poses" header={header} mode={mode} onModeChange={setMode} codeRequest={codeRequest}
        listLabel="Waypoints" properties={properties} holdProperties={false} code={code} canvas={canvas} canvasOverlay={overlay} />
    </main>
  );
}
