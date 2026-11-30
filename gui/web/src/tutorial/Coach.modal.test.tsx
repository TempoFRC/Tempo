import { usePracticeView } from "./controlState";
import { useState } from "react";
import { cleanup, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { Modal } from "../components/layout/Modal";
import { setWorkspaceActivity } from "../workspace/activity";
import { Coach } from "./Coach";
import { TutorialRuntime } from "./runtime";

let runtime: TutorialRuntime;
beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  runtime.open("editor-tools");
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "close-settings" && remaining > 0; remaining--) runtime.advance(true);
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ x: 10, y: 100, left: 10, top: 100, right: 90, bottom: 130, width: 80, height: 30, toJSON() {} });
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });
function Settings() {
  const [open, setOpen] = useState(true);
  usePracticeView("home", { settings: open });
  return <>{open && <Modal title="App Settings" onClose={() => setOpen(false)}>
    <div className="app-settings-panel"><input aria-label="Setting" /><button>Done</button></div>
  </Modal>}<Coach runtime={runtime} /></>;
}
it("includes the coach in the dialog focus boundary and routes portaled keys", () => {
  render(<Settings />);
  const dialog = screen.getByRole("dialog"), close = within(dialog).getByRole("button", { name: "Close" });
  const last = within(dialog).getByRole("button", { name: "Skip step" });
  expect(dialog).toContainElement(screen.getByRole("region", { name: "Lesson coach" }));
  close.focus(); fireEvent.keyDown(close, { key: "Tab", shiftKey: true });
  expect(last).toHaveFocus();
  fireEvent.keyDown(last, { key: "Tab" }); expect(close).toHaveFocus();
  last.focus(); fireEvent.keyDown(last, { key: "Escape" });
  expect(screen.queryByRole("dialog")).toBeNull();
});
it("closes Settings through an authored action before exposing Finish lesson", async () => {
  render(<Settings />);
  expect(screen.queryByRole("button", { name: "Finish lesson" })).toBeNull();
  expect(screen.getByRole("button", { name: "Close" })).toHaveAttribute("data-tutorial-target", "true");
  fireEvent.click(screen.getByRole("button", { name: "Close" }));
  await waitFor(() => expect(screen.getByRole("button", { name: "Finish lesson" })).toBeVisible());
  expect(screen.queryByRole("dialog")).toBeNull();
  expect(runtime.state.getState().record?.stepId).toBe("complete");
});
