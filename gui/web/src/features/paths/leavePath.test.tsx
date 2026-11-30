import { changeCode, codeValue } from "../../test/codeView";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { act, cleanup, render, screen } from "@testing-library/react";
import App from "../../app/App";
import { PlannerContext } from "../../planner/plannerContext";
import type { PlannerService } from "../../planner/types";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { writePreference } from "../../workspace/preferences";
import { useEditorStore } from "./pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";

const planner: PlannerService = {
  init: async () => {},
  planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16, width: 8, fieldCenter: [8, 4], symmetry: 0, shapes: [] }),
  planRouted: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
};
const path: PathProject = {
  id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: "start", x: 1, y: 4, heading: { fixedRad: 0 } }, { id: "end", x: 2, y: 4, heading: "any" }],
};

describe.each(["list", "code"])("leaving a path before its autosave in %s mode", (mode) => {
  beforeEach(() => {
    vi.useFakeTimers();
    localStorage.clear();
    writePreference("tempo-editor-mode:path", mode);
    useProjectStore.setState({ paths: {}, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState({ ...useBindingsStore.getInitialState(), hydrated: true });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    usePackStore.setState(usePackStore.getInitialState(), true);
    useSettingsStore.setState({ defaultLang: "java" });
    useProjectStore.getState().addPath(structuredClone(path));
    useEditorStore.getState().setScreen({ view: "path", id: path.id });
    render(<PlannerContext.Provider value={planner}><App /></PlannerContext.Provider>);
    if (mode === "code") expect(screen.getByLabelText("path code")).toBeVisible();
    act(() => useEditorStore.getState().moveWaypoint(1, 3, 4));
    expect(useEditorStore.getState().dirty).toBe(true);
    expect(useProjectStore.getState().paths[path.id].waypoints[1].x).toBe(2);
  });
  afterEach(() => { cleanup(); vi.useRealTimers(); });

  it.each(["replacementPending", "recoveryRequired"] as const)("leaves the saved path alone when %s takes the page down", (flag) => {
    const stored = localStorage.getItem("tempo.paths.v2");
    act(() => useBindingsStore.setState({ [flag]: true }));
    expect(screen.getByRole(flag === "replacementPending" ? "status" : "alert")).toHaveTextContent(
      flag === "replacementPending" ? "Loading workspace" : "Workspace recovery required");
    act(() => { window.dispatchEvent(new Event("pagehide")); vi.advanceTimersByTime(1000); });
    expect(useProjectStore.getState().paths[path.id].waypoints[1].x).toBe(2);
    expect(localStorage.getItem("tempo.paths.v2")).toBe(stored);
  });

  if (mode === "code") it.each(["replacementPending", "recoveryRequired"] as const)(
    "discards a pending code edit when %s closes the path", (flag) => {
      const stored = localStorage.getItem("tempo.paths.v2");
      const editor = screen.getByLabelText("path code") as HTMLElement;
      changeCode(editor, codeValue(editor).replace(".to(3, 4)", ".to(8.5, 4)"));
      expect(useEditorStore.getState().waypoints[1].x).toBe(3);
      act(() => useBindingsStore.setState({ [flag]: true }));
      act(() => { window.dispatchEvent(new Event("pagehide")); vi.advanceTimersByTime(1000); });
      expect(useEditorStore.getState().waypoints[1].x).toBe(3);
      expect(useProjectStore.getState().paths[path.id].waypoints[1].x).toBe(2);
      expect(localStorage.getItem("tempo.paths.v2")).toBe(stored);
    });
});
