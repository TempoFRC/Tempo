import { fireEvent, render, screen, within } from "@testing-library/react";
import { beforeEach, vi } from "vitest";
import { EditorShell, requestCodeMode, useEditorMode, type EditorShellProps } from "./EditorShell";
import { DOCUMENT_ATTRIBUTE } from "./editorDocuments";

beforeEach(() => localStorage.clear());

const props = (): EditorShellProps => ({
  header: <span>Path editor</span>, mode: "list", onModeChange: vi.fn(), listLabel: "Waypoints",
  outline: <button>Start point</button>, code: <textarea aria-label="Path code" />,
  canvas: <div>Field</div>, inspectorTitle: "Path settings", inspector: <input aria-label="Maximum speed" />,
});

const layout = () => screen.getByTestId("editor-header").parentElement!;
const panel = () => screen.getByRole("complementary", { name: "Selection" });
const tab = (name: string) => within(screen.getByRole("tablist", { name: "Panel" })).getByRole("tab", { name });

test("the field column holds the field, its floating controls and the timeline; the panel sits beside it", () => {
  render(<EditorShell {...props()} documentKind="path" canvasOverlay={<div>Tools</div>} timeline={<div>Timeline</div>} />);
  const canvas = screen.getByTestId("editor-canvas");
  expect(canvas).toHaveTextContent("Field");
  expect(canvas).toHaveTextContent("Tools");
  expect(canvas).toHaveAttribute(DOCUMENT_ATTRIBUTE, "path");
  const timeline = screen.getByTestId("editor-footer");
  expect(timeline).toHaveTextContent("Timeline");
  expect(timeline.parentElement).toBe(canvas.parentElement);
  expect(panel()).toHaveAttribute(DOCUMENT_ATTRIBUTE, "path");
  expect(panel().parentElement).toBe(canvas.parentElement!.parentElement);
});

test("Properties and Code are equal tabs; the panel keeps its width and Code carries the problem count", () => {
  const onModeChange = vi.fn();
  const view = render(<EditorShell {...props()} onModeChange={onModeChange} codeBadge={2} />);
  expect(tab("Properties")).toHaveAttribute("aria-selected", "true");
  expect(panel()).not.toHaveAttribute("data-wide");
  expect(within(tab("Code 2 to fix")).getByText("2")).toBeInTheDocument();
  fireEvent.click(tab("Code 2 to fix"));
  expect(onModeChange).toHaveBeenCalledWith("code");
  view.rerender(<EditorShell {...props()} mode="code" codeBadge={0} />);
  expect(tab("Code")).toHaveAttribute("aria-selected", "true");
  expect(panel()).not.toHaveAttribute("data-wide");
  expect(screen.getByLabelText("Path code")).toBeVisible();
});

test("the code tab mounts on first use and stays mounted, so its draft survives a switch back", () => {
  const view = render(<EditorShell {...props()} />);
  expect(screen.queryByLabelText("Path code")).toBeNull();
  view.rerender(<EditorShell {...props()} mode="code" />);
  fireEvent.change(screen.getByLabelText("Path code"), { target: { value: "draft" } });
  view.rerender(<EditorShell {...props()} mode="list" />);
  expect(screen.getByLabelText("Path code")).toHaveValue("draft");
  expect(screen.getByLabelText("Path code").closest("[role='tabpanel']")).toHaveAttribute("hidden");
});

test("a screen's own properties replace the list and inspector slots", () => {
  render(<EditorShell {...props()} properties={<p>Path settings here</p>} />);
  expect(screen.getByText("Path settings here")).toBeInTheDocument();
  expect(screen.queryByRole("button", { name: "Start point" })).toBeNull();
});

test("without its own properties a screen's list is the first section, then the selection's head and settings", () => {
  const deselect = vi.fn();
  render(<EditorShell {...props()} outlineTitle="3" inspectorActions={<button type="button">Delete step</button>}
    onInspectorClose={deselect} inspectorCloseLabel="Show the overview" />);
  const list = screen.getByRole("button", { name: /Waypoints/ });
  expect(list).toHaveAttribute("aria-expanded", "true");
  expect(list).toHaveTextContent("3");
  expect(screen.getByRole("button", { name: "Start point" })).toBeInTheDocument();
  const head = screen.getByTestId("editor-inspector").querySelector(".editor__panel-head")!;
  expect(head).toHaveTextContent("Path settings");
  expect([...head.querySelectorAll("button")].map((button) => button.getAttribute("aria-label") ?? button.textContent))
    .toEqual(["Delete step", "Show the overview"]);
  fireEvent.click(screen.getByRole("button", { name: "Show the overview" }));
  expect(deselect).toHaveBeenCalled();
  expect(screen.getByRole("button", { name: "Show the overview" })).toHaveAttribute("title", "Show the overview (Esc)");
});

test("an invalid code draft holds the properties with a way back to the code", () => {
  const onModeChange = vi.fn();
  render(<EditorShell {...props()} onModeChange={onModeChange} codeDraft={{ blocked: true, invalid: true }} />);
  expect(screen.getByTestId("code-draft-hold")).toHaveTextContent("Invalid code draft retained. Edit the code to repair it before changing waypoints.");
  expect(screen.getByRole("group", { name: "Waypoints editing" })).toBeDisabled();
  fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
  expect(onModeChange).toHaveBeenCalledWith("code");
});

test("a blocked draft that still parses takes no edits but keeps the properties' look", () => {
  const click = vi.fn();
  render(<EditorShell {...props()} outline={<button onClick={click}>Start point</button>} codeDraft={{ blocked: true, invalid: false }} />);
  expect(screen.queryByTestId("code-draft-hold")).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "Start point" }));
  expect(click).not.toHaveBeenCalled();
});

test("Ctrl+Alt+B hides and shows the panel, but not while typing", () => {
  render(<EditorShell {...props()} documentKind="path" />);
  fireEvent.keyDown(window, { key: "b", code: "KeyB", ctrlKey: true, altKey: true });
  expect(layout()).toHaveAttribute("data-panel-hidden", "true");
  fireEvent.keyDown(window, { key: "b", code: "KeyB", ctrlKey: true, altKey: true });
  expect(layout()).not.toHaveAttribute("data-panel-hidden");
  fireEvent.keyDown(screen.getByLabelText("Maximum speed"), { key: "b", code: "KeyB", ctrlKey: true, altKey: true });
  expect(layout()).not.toHaveAttribute("data-panel-hidden");
});

test("Ctrl+B leaves the list section to its own head and the panel shown, for the quick switch", () => {
  render(<EditorShell {...props()} documentKind="path" />);
  const list = () => screen.getByRole("button", { name: /^Waypoints/ });
  fireEvent.keyDown(window, { key: "b", code: "KeyB", ctrlKey: true });
  expect(list()).toHaveAttribute("aria-expanded", "true");
  expect(layout()).not.toHaveAttribute("data-panel-hidden");
  fireEvent.click(list());
  expect(list()).toHaveAttribute("aria-expanded", "false");
});

test("the tab is remembered per screen, and a code request opens the next editor on Code", () => {
  function Harness() {
    const [mode, setMode, codeRequest] = useEditorMode("path");
    return <EditorShell {...props()} mode={mode} onModeChange={setMode} codeRequest={codeRequest} />;
  }
  const view = render(<Harness />);
  fireEvent.click(tab("Code"));
  expect(layout()).toHaveAttribute("data-mode", "code");
  expect(localStorage.getItem("tempo-editor-mode:path")).toBe("code");
  fireEvent.click(tab("Properties"));
  expect(localStorage.getItem("tempo-editor-mode:path")).toBe("list");
  view.unmount();
  requestCodeMode("path");
  render(<Harness />);
  expect(layout()).toHaveAttribute("data-mode", "code");
});
