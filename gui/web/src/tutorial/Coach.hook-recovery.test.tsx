import { useState } from "react";
import { flushSync } from "react-dom";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { lessonById } from "./lessons";
import { revealControl, resolveControl } from "./revealControl";

beforeEach(() => {
  setWorkspaceActivity("practice"); useEditorStore.getState().setScreen({ view: "auto", id: "tutorial-auto" });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ x: 10, y: 100, left: 10, top: 100, right: 90, bottom: 130, width: 80, height: 30, toJSON() {} });
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });
function Drive({ selected = true, commandsOpen = true }: { selected?: boolean; commandsOpen?: boolean }) {
  const [open, setOpen] = useState(false);
  const [active, setActive] = useState(selected);
  const [section, setSection] = useState(commandsOpen);
  return <>
    <button data-testid="step-practice-drive" aria-pressed={active} onClick={() => setActive(true)}>Drive</button>
    {active && <section data-section="auto.commands">
      <button aria-expanded={section} onClick={() => setSection(!section)}>Waypoint commands</button>
      {section && <div data-testid="step-run-commands"><button data-run-entry="existing-hook" aria-expanded={open}
        onClick={() => flushSync(() => setOpen(!open))}>Edit Collect</button>
        {open && <button aria-label="command">Collect</button>}</div>}
    </section>}
  </>;
}
const steps = lessonById("auto-control")!.steps.filter((step) => /^hook-(leg|command|at|progress|required)/.test(step.id));
it.each(steps)("recovers the existing waypoint command before $id", (step) => {
  render(<Drive />);
  expect(resolveControl(step)).toMatchObject({ recovery: true, goal: "Click the waypoint command.", element: screen.getByRole("button", { name: "Edit Collect" }) });
  expect(screen.queryByLabelText("command")).toBeNull();
});
it("Show me highlights the existing entry before opening its command control", async () => {
  render(<Drive />);
  const step = steps.find((step) => step.id === "hook-command-menu")!;
  const seen: string[] = [];
  await act(async () => revealControl(step, (control) => seen.push(control.goal), new AbortController().signal));
  expect(seen).toEqual(["Click the waypoint command.", "Open Command."]);
  expect(screen.getByLabelText("command")).toHaveFocus();
});
it("points at Drive, then Waypoint commands, before the entry when a reload has cleared the selection", () => {
  render(<Drive selected={false} commandsOpen={false} />);
  const step = steps.find((candidate) => candidate.id === "hook-leg")!;
  const control = resolveControl(step);
  expect(control.recovery).toBe(true);
  expect(control.element).toBe(screen.getByRole("button", { name: "Drive" }));
  fireEvent.click(control.element!);
  expect(resolveControl(step).element).toBe(screen.getByRole("button", { name: "Waypoint commands" }));
  fireEvent.click(screen.getByRole("button", { name: "Waypoint commands" }));
  expect(resolveControl(step).element).toBe(screen.getByRole("button", { name: "Edit Collect" }));
});
