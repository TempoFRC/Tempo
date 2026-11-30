import { NumberField } from "../components/form/NumberField";
import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { useSettingsStore } from "../features/settings/settingsStore";
import { Coach } from "./Coach";
import { TutorialRuntime } from "./runtime";

let runtime: TutorialRuntime;
beforeEach(() => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg" });
  localStorage.clear(); setWorkspaceActivity("practice");
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  runtime.open("draw-route"); useEditorStore.getState().addWaypoint(9, 6);
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "place-x" && remaining > 0; remaining--) runtime.advance(true);
  useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ x: 10, y: 100, left: 10, top: 100, right: 90, bottom: 130, width: 80, height: 30, toJSON() {} });
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });
function PositionInput() {
  const x = useEditorStore((state) => state.waypoints[2].x);
  return <NumberField si="m" ariaLabel="waypoint x" value={x} onChange={(value) => useEditorStore.getState().moveWaypoint(2, value, 5)} />;
}
it("politely announces the next action and explanation while the input retains focus", async () => {
  render(<>    <div aria-label="Panel"><button role="tab" data-value="list" aria-selected="true" /></div>
    <div data-waypoint-head="2" /><div data-section="position"><button aria-expanded="true" /></div><div data-section="leg"><button aria-expanded="true" /></div>
    <PositionInput /><Coach runtime={runtime} /></>);
  const input = screen.getByLabelText("waypoint x"); act(() => input.focus());
  const live = screen.getByRole("status");
  expect(live).toHaveAttribute("aria-live", "polite"); expect(live).toHaveAttribute("aria-atomic", "true");
  expect(live).toHaveTextContent("Step 4 of 7. Enter 9.5 in X.");
  await act(async () => { fireEvent.input(input, { target: { value: "9.5" } }); });
  await waitFor(() => expect(live).toHaveTextContent("Step 5 of 7. Enter 6 in Y."));
  expect(input).toHaveFocus();
});
