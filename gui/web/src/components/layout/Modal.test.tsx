import { fireEvent, render, screen } from "@testing-library/react";
import { vi } from "vitest";
import { Modal } from "./Modal";

test("labels the dialog, keeps focus inside, and restores the opener", () => {
  const trigger = document.createElement("button");
  document.body.append(trigger);
  trigger.focus();
  const view = render(<Modal title="Create path" message="Path details" onClose={vi.fn()}
    footer={<button>Save</button>}>
    <input aria-label="Path name" autoFocus />
    <div hidden><button>Hidden action</button></div>
    <button disabled>Disabled action</button>
  </Modal>);
  expect(screen.getByRole("dialog", { name: "Create path" })).toHaveAccessibleDescription("Path details");
  expect(screen.getByLabelText("Path name")).toHaveFocus();
  const first = screen.getByRole("button", { name: "Close" });
  const last = screen.getByRole("button", { name: "Save" });
  last.focus();
  fireEvent.keyDown(last, { key: "Tab" });
  expect(first).toHaveFocus();
  fireEvent.keyDown(first, { key: "Tab", shiftKey: true });
  expect(last).toHaveFocus();
  view.unmount();
  expect(trigger).toHaveFocus();
  trigger.remove();
});

test("keeps background shortcuts out and lets a field consume Escape first", () => {
  const close = vi.fn(), background = vi.fn();
  window.addEventListener("keydown", background);
  try {
    render(<Modal title="Edit value" onClose={close}>
      <input aria-label="Value" onKeyDown={(event) => { if (event.key === "Escape") event.preventDefault(); }} />
      <button>Apply</button>
    </Modal>);
    fireEvent.keyDown(screen.getByLabelText("Value"), { key: "Escape" });
    expect(close).not.toHaveBeenCalled();
    fireEvent.keyDown(screen.getByRole("button", { name: "Apply" }), { key: "Delete" });
    expect(background).not.toHaveBeenCalled();
    fireEvent.keyDown(screen.getByRole("button", { name: "Apply" }), { key: "Escape" });
    expect(close).toHaveBeenCalledOnce();
    expect(background).not.toHaveBeenCalled();
  } finally { window.removeEventListener("keydown", background); }
});

test("a rerender preserves draft focus and uses the current close callback", () => {
  const initialClose = vi.fn(), nextClose = vi.fn();
  const view = render(<Modal title="Settings" onClose={initialClose}><input aria-label="Folder" /></Modal>);
  const folder = screen.getByLabelText("Folder");
  folder.focus();
  view.rerender(<Modal title="Settings" onClose={nextClose}><input aria-label="Folder" /></Modal>);
  expect(folder).toHaveFocus();
  fireEvent.keyDown(folder, { key: "Escape" });
  expect(initialClose).not.toHaveBeenCalled();
  expect(nextClose).toHaveBeenCalledOnce();
});

test("only the topmost dialog handles Escape", () => {
  const outerClose = vi.fn(), innerClose = vi.fn();
  render(<Modal title="Workspace" onClose={outerClose}>
    <Modal title="Confirm import" onClose={innerClose}><button>Confirm</button></Modal>
  </Modal>);
  fireEvent.keyDown(screen.getByRole("button", { name: "Confirm" }), { key: "Escape" });
  expect(innerClose).toHaveBeenCalledOnce();
  expect(outerClose).not.toHaveBeenCalled();
});

test("inner clicks do not dismiss the sheet but backdrop clicks do", () => {
  const close = vi.fn();
  render(<Modal title="Details" onClose={close}><button>Inspect</button></Modal>);
  fireEvent.click(screen.getByRole("button", { name: "Inspect" }));
  expect(close).not.toHaveBeenCalled();
  fireEvent.click(screen.getByRole("dialog").parentElement!);
  expect(close).toHaveBeenCalledOnce();
});

test("a dialog without controls can retain keyboard focus", () => {
  render(<Modal title="Loading">Loading project</Modal>);
  const dialog = screen.getByRole("dialog");
  expect(dialog).toHaveFocus();
  fireEvent.keyDown(dialog, { key: "Tab" });
  expect(dialog).toHaveFocus();
});

test("opening a previously closed dialog restores the current opener after child autoFocus", () => {
  const first = document.createElement("button"), opener = document.createElement("button");
  document.body.append(first, opener);
  first.focus();
  const content = <input aria-label="Name" autoFocus />;
  const view = render(<Modal open={false} title="Create">{content}</Modal>);
  opener.focus();
  view.rerender(<Modal open title="Create">{content}</Modal>);
  expect(screen.getByLabelText("Name")).toHaveFocus();
  view.rerender(<Modal open={false} title="Create">{content}</Modal>);
  expect(opener).toHaveFocus();
  view.unmount();
  first.remove(); opener.remove();
});

test("a toolbar sits between the title and the scrolling body", () => {
  render(<Modal title="Settings" onClose={vi.fn()} toolbar={<div role="tablist" aria-label="Sections" />}>
    <p>Body</p>
  </Modal>);
  const toolbar = screen.getByRole("tablist", { name: "Sections" }).parentElement!;
  expect(toolbar).toHaveClass("tempo-modal__toolbar");
  expect(toolbar.previousElementSibling).toHaveClass("tempo-modal__header");
  expect(toolbar.nextElementSibling).toHaveClass("tempo-modal__body");
  expect(toolbar.nextElementSibling).toContainElement(screen.getByText("Body"));
});

test("under StrictMode an autofocused field keeps focus when the dialog opens", async () => {
  const { StrictMode } = await import("react");
  const trigger = document.createElement("button");
  document.body.append(trigger);
  trigger.focus();
  const view = render(<StrictMode><Modal title="New folder" onClose={vi.fn()}><input aria-label="Folder name" autoFocus /></Modal></StrictMode>);
  expect(screen.getByLabelText("Folder name")).toHaveFocus();
  view.unmount();
  expect(trigger).toHaveFocus();
  trigger.remove();
});
