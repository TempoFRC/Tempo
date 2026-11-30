import { expect, test, vi } from "vitest";
import { render, screen, fireEvent } from "@testing-library/react";
import { EditorHeader } from "./EditorHeader";
import { useAppUiStore } from "../../app/appUiStore";
import { PracticeStageContext } from "../../app/shellMain";

test("renders the title and a state-carrying save button, with no Back", () => {
  const onSave = vi.fn();
  render(<EditorHeader title="My Path" kind="Path" dirty onSave={onSave} />);
  expect(screen.getByRole("heading", { level: 1, name: "My Path" })).toBeInTheDocument();
  const save = screen.getByRole("button", { name: "Save" });
  expect(save).toBeEnabled();
  fireEvent.click(save);
  expect(onSave).toHaveBeenCalled();
  expect(screen.queryByLabelText("back")).toBeNull();
});

test("a document's name opens the quick switch and a double click renames it", () => {
  useAppUiStore.setState({ quickSwitchOpen: false });
  const onRename = vi.fn();
  render(<EditorHeader document={{ kind: "path", id: "p1" }} title="Depot Run" onRename={onRename} />);
  const name = screen.getByRole("button", { name: "Depot Run" });
  expect(name).toHaveAttribute("title", "Switch path (Ctrl+B)");
  expect(name).toHaveAttribute("aria-haspopup", "dialog");
  fireEvent.click(name);
  expect(name).toHaveAttribute("aria-expanded", "true");
  expect(screen.getByRole("dialog", { name: "Switch path" })).toBeInTheDocument();
  fireEvent.click(name);
  expect(screen.queryByRole("dialog", { name: "Switch path" })).toBeNull();
  fireEvent.doubleClick(name);
  const input = screen.getByRole("textbox", { name: "Path name" });
  fireEvent.change(input, { target: { value: " Bump Run " } });
  fireEvent.keyDown(input, { key: "Enter" });
  expect(onRename).toHaveBeenCalledWith("Bump Run");
});

test("a clean document shows a disabled Saved button", () => {
  render(<EditorHeader title="P" dirty={false} onSave={() => {}} />);
  expect(screen.getByRole("button", { name: "Saved" })).toBeDisabled();
});

test("undo/redo buttons honor canUndo/canRedo and fire handlers", () => {
  const onUndo = vi.fn(), onRedo = vi.fn();
  render(<EditorHeader title="P" onUndo={onUndo} onRedo={onRedo} canUndo canRedo={false} />);
  const redo = screen.getByLabelText("redo");
  expect(redo).toBeDisabled();
  fireEvent.click(screen.getByLabelText("undo"));
  expect(onUndo).toHaveBeenCalled();
});

test("a history hold disables undo and redo and gives each its reason", () => {
  const onUndo = vi.fn(), onRedo = vi.fn();
  const hold = { undo: "Fix the code before undoing", redo: "Fix the code before redoing" };
  const { rerender } = render(<EditorHeader title="P" onUndo={onUndo} onRedo={onRedo} canUndo canRedo historyHold={hold} />);
  const undo = screen.getByRole("button", { name: "undo" }), redo = screen.getByRole("button", { name: "redo" });
  for (const [button, reason] of [[undo, hold.undo], [redo, hold.redo]] as const) {
    expect(button).toBeDisabled();
    expect(button).toHaveAttribute("title", reason);
    expect(button).toHaveAccessibleDescription(reason);
    // screen readers that skip a title still read the description.
    expect(document.getElementById(button.getAttribute("aria-describedby") ?? "")).toHaveTextContent(reason);
    fireEvent.click(button);
  }
  expect(onUndo).not.toHaveBeenCalled();
  expect(onRedo).not.toHaveBeenCalled();
  rerender(<EditorHeader title="P" onUndo={onUndo} onRedo={onRedo} canUndo canRedo />);
  expect(undo).toBeEnabled();
  expect(undo).toHaveAttribute("title", "Undo (Ctrl+Z)");
  expect(undo).not.toHaveAttribute("aria-describedby");
  expect(redo).toBeEnabled();
  expect(redo).toHaveAttribute("title", "Redo (Ctrl+Y)");
  expect(redo).not.toHaveAttribute("aria-describedby");
});

test("help affordance appears only when onHelp is provided", () => {
  const onHelp = vi.fn();
  const { rerender } = render(<EditorHeader title="P" />);
  expect(screen.queryByLabelText("keyboard shortcuts")).toBeNull();
  rerender(<EditorHeader title="P" onHelp={onHelp} />);
  fireEvent.click(screen.getByLabelText("keyboard shortcuts"));
  expect(onHelp).toHaveBeenCalled();
});

test("clicking a document title selects its name and Enter commits one trimmed rename", () => {
  const onRename = vi.fn();
  render(<EditorHeader title="Depot Run" kind="Path" onRename={onRename} />);
  expect(screen.getByRole("heading", { level: 1 })).toHaveAttribute("aria-label", "Depot Run");
  fireEvent.click(screen.getByRole("button", { name: "Rename path" }));
  const input = screen.getByRole("textbox", { name: "Path name" }) as HTMLInputElement;
  expect(input).toHaveFocus();
  expect(input.selectionStart).toBe(0);
  expect(input.selectionEnd).toBe("Depot Run".length);
  fireEvent.change(input, { target: { value: "  Bump Run  " } });
  fireEvent.keyDown(input, { key: "Enter" });
  expect(onRename).toHaveBeenCalledOnce();
  expect(onRename).toHaveBeenCalledWith("Bump Run");
  expect(screen.queryByRole("textbox")).toBeNull();
});

test("title editing saves on blur, cancels on Escape, and rejects blank names", () => {
  const onRename = vi.fn();
  render(<EditorHeader title="Cycle" kind="Auto" onRename={onRename} />);
  for (const action of ["Escape", "blank", "blur"]) {
    fireEvent.click(screen.getByRole("button", { name: "Rename auto" }));
    const input = screen.getByRole("textbox", { name: "Auto name" });
    fireEvent.change(input, { target: { value: action === "blank" ? "  " : "Score" } });
    if (action === "Escape") fireEvent.keyDown(input, { key: "Escape" });
    else fireEvent.blur(input);
    expect(onRename).toHaveBeenCalledTimes(action === "blur" ? 1 : 0);
  }
  expect(onRename).toHaveBeenCalledWith("Score");
});

test("a disabled rename leaves the document title readable", () => {
  render(<EditorHeader title="Cycle" kind="Auto" onRename={vi.fn()} renameDisabled />);
  expect(screen.getByRole("heading", { name: "Cycle" })).toBeVisible();
  expect(screen.getByRole("button", { name: "Rename auto" })).toBeDisabled();
});

test.each(["Enter", "blur"])("a rename blocked while typing cannot commit on %s", (action) => {
  const onRename = vi.fn();
  const props = { title: "Cycle", kind: "Auto", onRename };
  const { rerender } = render(<EditorHeader {...props} />);
  fireEvent.click(screen.getByRole("button", { name: "Rename auto" }));
  const input = screen.getByRole("textbox", { name: "Auto name" });
  fireEvent.change(input, { target: { value: "Other cycle" } });
  rerender(<EditorHeader {...props} renameDisabled />);
  if (action === "blur") fireEvent.blur(input);
  else fireEvent.keyDown(input, { key: action });
  expect(onRename).not.toHaveBeenCalled();
  expect(screen.getByRole("heading", { name: "Cycle" })).toBeVisible();
});

test("in Learn's stage the header reads Practice before the document name", () => {
  render(<PracticeStageContext.Provider value><EditorHeader document={{ kind: "path", id: "p1" }} title="Across field" /></PracticeStageContext.Provider>);
  expect(screen.getByText("Practice")).toHaveClass("practice-bar__label");
  expect(screen.getByRole("button", { name: "Across field" })).toBeInTheDocument();
});

