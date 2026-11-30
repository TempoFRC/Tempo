import { useRef } from "react";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { ResizeDivider, usePanelWidth } from "./ResizeDivider";

let available = 1000;
let reserve = 360;

function Harness({ side = "right", name = "test" }: { side?: "left" | "right"; name?: string }) {
  const panelRef = useRef<HTMLElement>(null), containerRef = useRef<HTMLDivElement>(null);
  const pane = usePanelWidth(name);
  return <div ref={containerRef} data-testid="container">
    <aside ref={panelRef} id="sidebar" data-testid="panel" style={{ width: pane.width ?? 320 }}>
      <input aria-label="Document field" defaultValue="Unchanged" />
      <ResizeDivider panelRef={panelRef} containerRef={containerRef} side={side} minWidth={280} maxWidth={720}
        reserveWidth={() => reserve} label="Resize sidebar" value={pane.width}
        onResize={pane.resize} onCommit={pane.commit} onReset={pane.reset} />
    </aside>
  </div>;
}

function pointer(target: Element | Window, type: string, x: number, options: { id?: number; button?: number; primary?: boolean } = {}) {
  const event = new MouseEvent(type, { bubbles: true, cancelable: true, clientX: x, button: options.button ?? 0 });
  Object.defineProperties(event, { pointerId: { value: options.id ?? 1 }, isPrimary: { value: options.primary ?? true } });
  fireEvent(target, event);
  return event;
}

const edge = () => screen.getByRole("separator", { name: "Resize sidebar" });
const width = () => Number.parseFloat(screen.getByTestId("panel").style.width);
const saved = (key = "test") => localStorage.getItem(`tempo-panel-width:${key}`);

beforeEach(() => {
  localStorage.clear(); available = 1000; reserve = 360;
  vi.spyOn(HTMLElement.prototype, "getBoundingClientRect").mockImplementation(function (this: HTMLElement) {
    const width = this.dataset.testid === "container" ? available : this.dataset.testid === "panel" ? Number.parseFloat(this.style.width) : 8;
    return new DOMRect(0, 0, width, 600);
  });
});

afterEach(() => { cleanup(); vi.restoreAllMocks(); });

test.each(["right", "left"] as const)("dragging the %s edge follows the pointer and saves on release only", (side) => {
  const view = render(<Harness side={side} />);
  const x = side === "right" ? 400 : 240;
  pointer(edge(), "pointerdown", 320);
  expect(document.documentElement).toHaveAttribute("data-panel-resizing");
  expect(pointer(window, "pointermove", x).defaultPrevented).toBe(true);
  expect(width()).toBe(400);
  expect(saved()).toBeNull();
  pointer(window, "pointerup", x);
  expect(saved()).toBe("400");
  expect(document.documentElement).not.toHaveAttribute("data-panel-resizing");
  expect(screen.getByLabelText("Document field")).toHaveValue("Unchanged");
  view.unmount();
  render(<Harness side={side} />);
  expect(width()).toBe(400);
});

test("a click without a drag leaves the responsive default unset", () => {
  render(<Harness />);
  pointer(edge(), "pointerdown", 320);
  pointer(window, "pointerup", 320);
  expect(width()).toBe(320);
  expect(saved()).toBeNull();
});

test("clicking an edge does not clamp an existing width outside its current limits", () => {
  localStorage.setItem("tempo-panel-width:test", "250");
  render(<Harness />);
  pointer(edge(), "pointerdown", 250);
  pointer(window, "pointerup", 250);
  expect(width()).toBe(250);
  expect(saved()).toBe("250");
});

test.each(["ArrowUp", "ArrowDown", "Delete", "Backspace", " "])("%s on the edge cannot edit the document behind it", (key) => {
  const editDocument = vi.fn();
  window.addEventListener("keydown", editDocument);
  try {
    render(<Harness />);
    fireEvent.keyDown(edge(), { key });
    expect(editDocument).not.toHaveBeenCalled();
    expect(width()).toBe(320);
    expect(saved()).toBeNull();
  } finally { window.removeEventListener("keydown", editDocument); }
});

test("pointer dragging clears a keyboard focus indicator without focusing the edge again", () => {
  render(<Harness />);
  act(() => edge().focus());
  expect(edge()).toHaveFocus();
  pointer(edge(), "pointerdown", 320);
  expect(edge()).not.toHaveFocus();
  pointer(window, "pointerup", 400);
  expect(edge()).not.toHaveFocus();
});

test("width stays within the panel limits and leaves room for content", () => {
  render(<Harness />);
  pointer(edge(), "pointerdown", 320);
  pointer(window, "pointermove", -900);
  expect(width()).toBe(280);
  pointer(window, "pointermove", 2000);
  expect(width()).toBe(640);
  reserve = 500;
  pointer(window, "pointerup", 2000);
  expect(width()).toBe(500);
  expect(saved()).toBe("500");
});

test.each(["Escape", "pointercancel", "blur", "resize", "lostpointercapture"])("%s cancels the draft without replacing the saved width", (cause) => {
  localStorage.setItem("tempo-panel-width:test", "380");
  render(<Harness />);
  pointer(edge(), "pointerdown", 380);
  pointer(window, "pointermove", 480);
  expect(width()).toBe(480);
  if (cause === "Escape") {
    const event = new KeyboardEvent("keydown", { key: "Escape", bubbles: true, cancelable: true });
    fireEvent(window, event);
    expect(event.defaultPrevented).toBe(true);
  } else if (cause === "pointercancel") pointer(window, cause, 480);
  else if (cause === "lostpointercapture") fireEvent(edge(), new Event(cause));
  else fireEvent(window, new Event(cause));
  expect(width()).toBe(380);
  expect(saved()).toBe("380");
  expect(document.documentElement).not.toHaveAttribute("data-panel-resizing");
  pointer(window, "pointermove", 600);
  expect(width()).toBe(380);
});

test("canceling a drag restores an unset default", () => {
  render(<Harness />);
  pointer(edge(), "pointerdown", 320);
  pointer(window, "pointermove", 500);
  fireEvent.keyDown(window, { key: "Escape" });
  expect(width()).toBe(320);
  expect(saved()).toBeNull();
});

test("unmounting during a drag removes capture listeners and the global cursor", () => {
  const view = render(<Harness />);
  pointer(edge(), "pointerdown", 320);
  pointer(window, "pointermove", 400);
  view.unmount();
  expect(document.documentElement).not.toHaveAttribute("data-panel-resizing");
  pointer(window, "pointerup", 450);
  expect(saved()).toBeNull();
});

test("unrelated pointers, secondary buttons and non-primary touches cannot resize", () => {
  render(<Harness />);
  pointer(edge(), "pointerdown", 320, { button: 2 });
  pointer(edge(), "pointerdown", 320, { primary: false });
  expect(document.documentElement).not.toHaveAttribute("data-panel-resizing");
  pointer(edge(), "pointerdown", 320);
  pointer(window, "pointermove", 500, { id: 2 });
  pointer(window, "pointerup", 500, { id: 2 });
  expect(width()).toBe(320);
  expect(saved()).toBeNull();
  pointer(window, "pointerup", 400);
  expect(width()).toBe(400);
});

test.each(["right", "left"] as const)("keyboard resizing on the %s edge follows direction, bounds and reset", (side) => {
  render(<Harness side={side} />);
  expect(edge()).toHaveAttribute("aria-orientation", "vertical");
  expect(edge()).toHaveAttribute("aria-controls", "sidebar");
  act(() => edge().focus());
  fireEvent.keyDown(edge(), { key: side === "right" ? "ArrowRight" : "ArrowLeft" });
  expect(width()).toBe(330);
  fireEvent.keyDown(edge(), { key: side === "right" ? "ArrowRight" : "ArrowLeft", shiftKey: true });
  expect(width()).toBe(370);
  fireEvent.keyDown(edge(), { key: "End" });
  expect(width()).toBe(640);
  fireEvent.keyDown(edge(), { key: "Home" });
  expect(width()).toBe(280);
  fireEvent.keyDown(edge(), { key: "Enter" });
  expect(width()).toBe(320);
  expect(saved()).toBeNull();
});

test("double-click restores the default without changing document input", () => {
  localStorage.setItem("tempo-panel-width:test", "500");
  render(<Harness />);
  fireEvent.doubleClick(edge());
  expect(width()).toBe(320);
  expect(saved()).toBeNull();
  expect(screen.getByLabelText("Document field")).toHaveValue("Unchanged");
});

test("switching views loads each view's own saved width immediately", () => {
  localStorage.setItem("tempo-panel-width:code", "550");
  const view = render(<Harness name="list" />);
  fireEvent.keyDown(edge(), { key: "ArrowRight" });
  expect(saved("list")).toBe("330");
  view.rerender(<Harness name="code" />);
  expect(width()).toBe(550);
  fireEvent.keyDown(edge(), { key: "ArrowLeft" });
  expect(saved("code")).toBe("540");
  view.rerender(<Harness name="list" />);
  expect(width()).toBe(330);
});

test("switching views during a drag abandons its unsaved width", () => {
  const view = render(<Harness name="list" />);
  pointer(edge(), "pointerdown", 320);
  pointer(window, "pointermove", 500);
  view.rerender(<Harness name="code" />);
  expect(width()).toBe(320);
  expect(document.documentElement).not.toHaveAttribute("data-panel-resizing");
  pointer(window, "pointerup", 500);
  expect(saved("list")).toBeNull();
  expect(saved("code")).toBeNull();
});

test.each(["NaN", "Infinity", "-10", "0", "900000", "", "{}"])("invalid stored size %j uses the default", (raw) => {
  localStorage.setItem("tempo-panel-width:test", raw);
  render(<Harness />);
  expect(width()).toBe(320);
});

test("resizes when browser storage is unavailable", () => {
  vi.spyOn(Storage.prototype, "getItem").mockImplementation(() => { throw new Error("Unavailable"); });
  vi.spyOn(Storage.prototype, "setItem").mockImplementation(() => { throw new Error("Unavailable"); });
  vi.spyOn(Storage.prototype, "removeItem").mockImplementation(() => { throw new Error("Unavailable"); });
  render(<Harness />);
  pointer(edge(), "pointerdown", 320);
  pointer(window, "pointerup", 400);
  expect(width()).toBe(400);
  fireEvent.doubleClick(edge());
  expect(width()).toBe(320);
});
