import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useState } from "react";
import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { Select } from "../components/form/Select";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { Coach } from "./Coach";
import { TutorialRuntime } from "./runtime";

let runtime: TutorialRuntime;
beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ x: 500, y: 400, left: 500, top: 400, right: 600, bottom: 430, width: 100, height: 30, toJSON() {} });
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });

function speedSource(valueAtStart = "defaults", remount = false) {
  runtime.open("speed-and-scope");
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "custom-limits-menu" && remaining > 0; remaining--) runtime.advance(true);
  useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" });
  const choose = vi.fn();
  function Source() {
    const [value, setValue] = useState(valueAtStart);
    return <>      <div aria-label="Panel"><button role="tab" data-value="list" aria-selected="true" /></div>
      <div data-waypoint-head="1" /><div data-section="position"><button aria-expanded="true" /></div><div data-section="leg"><button aria-expanded="true" /></div>
      <Select key={remount ? value : undefined} aria-label="waypoint limits source" value={value} onChange={(value) => { choose(value); setValue(value); }}
        options={[{ value: "defaults", label: "Default limits" }, { value: "custom", label: "Custom" }]} /></>;
  }
  render(<><Source /><Coach runtime={runtime} /></>);
  const trigger = screen.getByRole("combobox"); trigger.focus();
  return { trigger, choose };
}

it.each(["Enter", " ", "ArrowDown"])("opens a menu with %s and accepts only the selected option", async (key) => {
  const { trigger, choose } = speedSource();
  fireEvent.keyDown(trigger, { key });
  await waitFor(() => expect(runtime.state.getState().record?.stepId).toBe("custom-limits"));
  fireEvent.keyDown(trigger, { key: "Home" });
  await act(async () => { await new Promise((resolve) => setTimeout(resolve, 20)); });
  expect(runtime.state.getState().passed).toBe(false);
  fireEvent.keyDown(trigger, { key: "ArrowDown" });
  fireEvent.keyDown(trigger, { key: "Enter" });
  await waitFor(() => expect(runtime.state.getState().record?.stepId).toBe("set-speed"));
  expect(choose).toHaveBeenCalledWith("custom");
});

it("accepts the focused tree item's activation for its highlighted auto row", async () => {
  runtime.open("autos"); runtime.advance(true);
  useAutoEditorStore.getState().loadAuto("tutorial-auto");
  useEditorStore.getState().setScreen({ view: "auto", id: "tutorial-auto" });
  const select = vi.fn(() => useAutoEditorStore.setState({ selectedNodeId: "practice-return" }));
  render(<><div role="treeitem" tabIndex={0} onKeyDown={(event) => { if (event.key === "Enter") select(); }}>
    <div data-testid="step-practice-return"><div className="step__row">Return drive</div></div>
  </div><Coach runtime={runtime} /></>);
  fireEvent.keyDown(screen.getByRole("treeitem"), { key: "Enter" });
  await waitFor(() => expect(runtime.state.getState().record?.stepId).toBe("drive-menu"));
  expect(select).toHaveBeenCalledOnce();
});


it.each(["defaults", "custom"])("does not credit typeahead Space until Custom is committed (initial %s)", async (value) => {
  const { trigger, choose } = speedSource(value);
  fireEvent.keyDown(trigger, { key: "Enter" });
  await waitFor(() => expect(runtime.state.getState().record?.stepId).toBe("custom-limits"));
  fireEvent.keyDown(trigger, { key: "c" });
  fireEvent.keyDown(trigger, { key: " " });
  await act(async () => { await new Promise((resolve) => setTimeout(resolve, 250)); });
  expect(runtime.state.getState().record?.stepId).toBe("custom-limits");
  expect(runtime.state.getState().passed).toBe(false);
  expect(trigger).toHaveAttribute("aria-expanded", "true");
  expect(trigger).toHaveAttribute("value", value);
  expect(choose).not.toHaveBeenCalled();
  fireEvent.keyDown(trigger, { key: "Enter" });
  await waitFor(() => expect(runtime.state.getState().record?.stepId).toBe("set-speed"));
  expect(trigger).toHaveAttribute("value", "custom");
});


it("credits the resulting selection when the editor remounts its combobox", async () => {
  const { trigger } = speedSource("defaults", true);
  fireEvent.keyDown(trigger, { key: "Enter" });
  await waitFor(() => expect(runtime.state.getState().record?.stepId).toBe("custom-limits"));
  fireEvent.keyDown(trigger, { key: "ArrowDown" });
  fireEvent.keyDown(trigger, { key: "Enter" });
  await waitFor(() => expect(runtime.state.getState().record?.stepId).toBe("set-speed"));
  expect(trigger.isConnected).toBe(false);
  expect(screen.getByRole("combobox")).toHaveAttribute("value", "custom");
});
