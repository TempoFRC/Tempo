import { describe, it, expect, beforeEach } from "vitest";
import { render, screen, fireEvent, act, within } from "@testing-library/react";
import { AutoToolbar } from "./AutoFieldControls";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { usePackStore } from "../packs/packStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { findNode, type SetlistNode } from "./tree";

const drivePath = (id: string, extra: Partial<PathProject> = {}): PathProject => ({
  id, name: "Depot Run", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: { fixedRad: 0 } }], ...extra,
});

describe("the auto tool bar's Mirror auto", () => {
  beforeEach(() => {
    localStorage.clear();
    useSettingsStore.setState({ units: "m" });
    usePackStore.setState(usePackStore.getInitialState(), true);
    useProjectStore.setState({ paths: { run: drivePath("run") }, autos: {}, hydrated: true });
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    const a = useProjectStore.getState().newAuto("A");
    useAutoEditorStore.getState().loadAuto(a.id);
  });

  it("mirrors every drive step as one undo step, leaving a saved start pose alone", () => {
    const store = useAutoEditorStore.getState();
    const drive = store.addComposer(store.auto!.root.id, "run")!;
    store.setAutoField({ startPose: { x: 2, y: 1.5, headingRad: 0.25 } });
    render(<AutoToolbar />);
    const flip = screen.getByRole("button", { name: "Mirror auto" });
    expect(flip).toHaveAttribute("title", "Mirror auto");
    fireEvent.click(flip);
    const copy = Object.values(useProjectStore.getState().paths).find((path) => path.mirrorOf === "run")!;
    const auto = useAutoEditorStore.getState().auto!;
    expect(findNode(auto.root, drive)).toMatchObject({ composerId: copy.id });
    expect(auto.startPose).toEqual({ x: 2, y: 1.5, headingRad: 0.25 });
    act(() => useAutoEditorStore.getState().undo());
    expect(findNode(useAutoEditorStore.getState().auto!.root, drive)).toMatchObject({ composerId: "run" });
  });

  it("asks once before mirroring several steps back from copies that no longer mirror their originals", () => {
    useProjectStore.setState((st) => ({ paths: { ...st.paths, feed: drivePath("feed", { name: "Feed" }) } }));
    const store = useAutoEditorStore.getState();
    const first = store.addComposer(store.auto!.root.id, "run")!;
    const second = store.addComposer(store.auto!.root.id, "feed")!;
    render(<AutoToolbar />);
    const flip = screen.getByRole("button", { name: "Mirror auto" });
    fireEvent.click(flip);
    const driven = () => [first, second].map((id) => (findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, id) as Extract<SetlistNode, { kind: "composer" }>).composerId);
    const copies = driven();
    for (const id of copies) {
      const copy = useProjectStore.getState().paths[id];
      act(() => useProjectStore.getState().updatePath(id, { waypoints: [copy.waypoints[0], { ...copy.waypoints[1], x: 4 }] }));
    }
    fireEvent.click(flip);
    const dialog = screen.getByRole("dialog", { name: "Mirror back to the original paths?" });
    expect(dialog).toHaveTextContent('"Depot Run (mirrored)" and "Feed (mirrored)" no longer mirror their original paths.');
    expect(driven()).toEqual(copies);
    fireEvent.click(within(dialog).getByRole("button", { name: "Mirror back" }));
    expect(driven()).toEqual(["run", "feed"]);
    expect(copies.map((id) => useProjectStore.getState().paths[id]?.waypoints[1].x)).toEqual([4, 4]);
  });

  it("is unavailable with nothing to mirror or while the code is blocked", () => {
    render(<AutoToolbar />);
    const flip = screen.getByRole("button", { name: "Mirror auto" });
    expect(flip).toBeDisabled();
    // a saved start pose alone gives nothing to mirror.
    act(() => { useAutoEditorStore.getState().setAutoField({ startPose: { x: 1, y: 1, headingRad: 0 } }); });
    expect(flip).toBeDisabled();
    act(() => { useAutoEditorStore.getState().addComposer(useAutoEditorStore.getState().auto!.root.id, "run"); });
    expect(flip).toBeEnabled();
    act(() => useAutoEditorStore.getState().setCodeBlocked(true));
    expect(flip).toBeDisabled();
  });

  it("shows the mirror's error in a dialog and leaves the auto unchanged", () => {
    useProjectStore.setState({ paths: { run: drivePath("run", {
      waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: { fixedRad: 0 }, crossings: [{ terrainId: "Missing", allowanceM: 0.5 }] }],
    }) } });
    const store = useAutoEditorStore.getState();
    store.addComposer(store.auto!.root.id, "run");
    render(<AutoToolbar />);
    const before = useAutoEditorStore.getState().auto;
    fireEvent.click(screen.getByRole("button", { name: "Mirror auto" }));
    const dialog = screen.getByRole("dialog", { name: "Cannot mirror" });
    expect(dialog).toHaveTextContent(/Missing/);
    expect(useAutoEditorStore.getState().auto).toBe(before);
    fireEvent.click(within(dialog).getAllByRole("button", { name: "Close" })[0]);
    expect(screen.queryByRole("dialog")).toBeNull();
  });
});
