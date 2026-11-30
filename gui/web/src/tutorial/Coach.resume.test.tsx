import { cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { WaypointInspector } from "../features/paths/WaypointInspector";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { resolveControl } from "./revealControl";
import { lessonById, seedPath } from "./lessons";

beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  useEditorStore.getState().loadProject(seedPath("speed-and-scope"));
  useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ x: 10, y: 100, left: 10, top: 100, right: 90, bottom: 130, width: 80, height: 30, toJSON() {} });
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });
function Inspector() {
  return <>    <div aria-label="Panel"><button role="tab" data-value="list" aria-selected="true" /></div>
    <div data-waypoint-head="1" /><div data-section="position"><button aria-expanded="true" /></div><div data-section="leg"><button aria-expanded="true" /></div>
    <WaypointInspector index={1} /></>;
}
it.each(["set-speed", "set-speed"])("recovers the transient Custom limits editor when resuming %s", (id) => {
  const step = lessonById("speed-and-scope")!.steps.find((step) => step.id === id)!;
  const view = render(<Inspector />);
  fireEvent.click(screen.getByRole("combobox", { name: "waypoint limits source" }));
  fireEvent.click(screen.getByRole("option", { name: /^Custom/ }));
  expect(screen.getByLabelText("max vel")).toBeInTheDocument();
  view.unmount();
  // a Custom choice with no value stored yet is not kept across a remount, so the coach leads back to it.
  render(<Inspector />);
  expect(screen.queryByLabelText("max vel")).toBeNull();
  expect(screen.getByRole("combobox", { name: "waypoint limits source" })).toHaveValue("defaults");
  expect(resolveControl(step)).toMatchObject({ goal: "Open Speed.", recovery: true });
  fireEvent.click(resolveControl(step).element!);
  expect(resolveControl(step)).toMatchObject({ goal: "Choose Custom.", recovery: true });
  fireEvent.click(resolveControl(step).element!);
  const control = resolveControl(step);
  expect(control.recovery).toBe(false);
  expect(control.element === screen.getByLabelText("max vel")).toBe(true);
  expect(useEditorStore.getState().waypoints[1].maxVel).toBeUndefined();
});
