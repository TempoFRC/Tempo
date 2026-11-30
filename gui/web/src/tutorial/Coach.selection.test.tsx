import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { Coach } from "./Coach";
import { TutorialRuntime } from "./runtime";
import { revealControl } from "./revealControl";

let runtime: TutorialRuntime;
beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  runtime.open("draw-route"); useEditorStore.getState().addWaypoint(9, 6); useEditorStore.getState().select(null);
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "select-2" && remaining > 0; remaining--) runtime.advance(true);
  useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ x: 10, y: 100, left: 10, top: 100, right: 90, bottom: 130, width: 80, height: 30, toJSON() {} });
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });
/** Waypoint 2's bar in the timeline, which the lesson selects it from, beside a control that deletes it. */
function Row({ select = true }: { select?: boolean }) {
  const pick = () => { if (select) useEditorStore.getState().select(2); };
  return <div>
    <button type="button" data-testid="leg-bar-2" onClick={pick} onKeyDown={(event) => { if (event.key === "Enter") pick(); }}>Leg 2</button>
    <button onClick={() => useEditorStore.getState().deleteWaypoint(2)}>Delete Leg 2</button>
  </div>;
}
it("excludes Delete from the spotlight and never credits its click as a selection", async () => {
  render(<><Row /><Coach runtime={runtime} /></>);
  expect(document.querySelector('[data-tutorial-target="true"]')).toBe(screen.getByRole("button", { name: "Leg 2" }));
  expect(document.querySelector('[data-tutorial-target="true"]')).not.toContainElement(screen.getByRole("button", { name: "Delete Leg 2" }));
  fireEvent.click(screen.getByRole("button", { name: "Delete Leg 2" }));
  await act(async () => { await new Promise((resolve) => setTimeout(resolve, 250)); });
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
  expect(runtime.state.getState().record?.stepId).toBe("select-2");
  expect(runtime.state.getState().passed).toBe(false);
});
it("requires the intended waypoint selection as well as the target gesture", async () => {
  render(<><Row select={false} /><Coach runtime={runtime} /></>);
  fireEvent.click(screen.getByText("Leg 2"));
  await act(async () => { await new Promise((resolve) => setTimeout(resolve, 250)); });
  expect(runtime.state.getState().passed).toBe(false);
});
it.each(["pointer", "keyboard"])("accepts a real row selection by %s", async (method) => {
  render(<><Row /><Coach runtime={runtime} /></>);
  if (method === "pointer") fireEvent.click(screen.getByText("Leg 2"));
  else fireEvent.keyDown(screen.getByRole("button", { name: "Leg 2" }), { key: "Enter" });
  await waitFor(() => expect(runtime.state.getState().record?.stepId).toBe("place-x"));
  expect(useEditorStore.getState().selected).toBe(2);
});
it("Show me focuses the highlighted bar without selecting it", async () => {
  render(<><Row /><Coach runtime={runtime} /></>);
  const step = runtime.state.getState().lesson!.steps.find((step) => step.id === "select-2")!;
  await act(async () => revealControl(step, () => {}, new AbortController().signal));
  expect(screen.getByRole("button", { name: "Leg 2" })).toHaveFocus();
  expect(useEditorStore.getState().selected).toBeNull();
  expect(runtime.state.getState().passed).toBe(false);
});
