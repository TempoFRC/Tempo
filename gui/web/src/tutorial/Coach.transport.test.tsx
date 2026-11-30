import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { LESSONS } from "./lessons";
import { revealControl, resolveControl } from "./revealControl";
import { TutorialRuntime } from "./runtime";
import { useState } from "react";
import { flushSync } from "react-dom";

let runtime: TutorialRuntime;
beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  runtime.open("first-motion");
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "pause" && remaining > 0; remaining--) runtime.advance(true);
  useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ x: 10, y: 100, left: 10, top: 100, right: 90, bottom: 130, width: 80, height: 30, toJSON() {} });
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });

function Transport({ playing = false }: { playing?: boolean }) {
  const [active, setActive] = useState(playing);
  return <div data-testid="path-timeline"><button aria-label={active ? "pause" : "play"} onClick={() => flushSync(() => setActive(!active))}>{active ? "Pause" : "Play"}</button></div>;
}
it.each(["finished", "reload", "Back"])("offers Play before Pause after %s", (reason) => {
  if (reason === "reload") runtime.open("first-motion");
  if (reason === "Back") { runtime.advance(true); runtime.back(); }
  useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" });
  render(<Transport />);
  const step = LESSONS[0].steps.find((step) => step.id === "pause")!;
  expect(resolveControl(step)).toMatchObject({ recovery: true, goal: "Press Play.", element: screen.getByRole("button", { name: "play" }) });
  fireEvent.click(screen.getByRole("button"));
  expect(resolveControl(step)).toMatchObject({ recovery: false, goal: "Press Pause.", element: screen.getByRole("button", { name: "pause" }) });
});
it("Show me highlights Play before restarting the transport and accepts an already stopped preview", async () => {
  render(<Transport />);
  const step = LESSONS[0].steps.find((step) => step.id === "pause")!;
  const highlighted: string[] = [];
  await act(async () => revealControl(step, (control) => highlighted.push(control.goal), new AbortController().signal));
  expect(highlighted).toEqual(["Press Play.", "Press Pause."]);
  expect(screen.getByRole("button", { name: "pause" })).toHaveFocus();
  expect(runtime.state.getState().passed).toBe(true);
});
