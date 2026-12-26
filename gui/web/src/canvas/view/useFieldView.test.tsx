import { useRef, type ReactNode } from "react";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { beforeEach, describe, expect, it, vi } from "vitest";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { FieldViewBar, fieldViewHint } from "./FieldViewControls";
import { FieldKeyToggle } from "./FieldKey";
import { useFieldView, type FieldView } from "./useFieldView";
import { fieldEditHeld } from "./fieldEditHold";
import type { AuthoringAlliance } from "./fieldCamera";

let view: FieldView;
const edit = vi.fn();
const click = vi.fn();
const editMove = vi.fn();
const editUp = vi.fn();
const route = [{ x: 2, y: 3 }, { x: 4, y: 5 }];

function Harness({ alliance = "blue", id = "path", points = route, fieldLen = 16, extra }: {
  alliance?: AuthoringAlliance; id?: string; points?: { x: number; y: number }[]; fieldLen?: number; extra?: ReactNode;
}) {
  const ref = useRef<HTMLCanvasElement>(null);
  view = useFieldView(ref, { documentKey: id, fieldLen, fieldWid: 8, alliance, points });
  return <><canvas ref={ref} width={800} height={800} tabIndex={0} data-testid="canvas"
    onPointerDown={edit} onPointerMove={editMove} onPointerUp={editUp} onClick={click} /><FieldViewBar view={view} fieldKey={extra} /></>;
}

function canvas() {
  const c = screen.getByTestId("canvas") as HTMLCanvasElement;
  c.getBoundingClientRect = () => ({ left: 10, top: 20, width: 800, height: 800, right: 810, bottom: 820, x: 10, y: 20, toJSON: () => {} });
  c.setPointerCapture = vi.fn(); c.hasPointerCapture = () => true; c.releasePointerCapture = vi.fn();
  Object.defineProperty(c, "clientHeight", { value: 800, configurable: true });
  return c;
}

function pointer(c: HTMLCanvasElement | Window, type: string, x = 410, y = 420, button = 0, id = 1) {
  const event = new MouseEvent(type, { clientX: x, clientY: y, button, bubbles: true, cancelable: true });
  Object.defineProperty(event, "pointerId", { value: id });
  fireEvent(c, event);
}

beforeEach(() => {
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  edit.mockClear(); click.mockClear(); editMove.mockClear(); editUp.mockClear();
});

describe("field view controls", () => {
  it.each(["blue", "red"] as const)("opens on the configured %s alliance half", (alliance) => {
    useSettingsStore.setState({ defaultFieldFocus: "alliance" });
    render(<Harness alliance={alliance} />); canvas();
    expect(view.getTransform().pxToField(400, 400)).toEqual([alliance === "red" ? 12 : 4, 4]);
    expect(screen.getByRole("button", { name: alliance === "red" ? "Red side" : "Blue side" })).toHaveAttribute("aria-pressed", "true");
    expect(screen.getByLabelText("Field zoom")).toHaveTextContent("200%");
  });

  it("carries how the view moves in the field's Key", () => {
    render(<Harness extra={<FieldKeyToggle sections={[]} hint={fieldViewHint("route")} />} />);
    expect(screen.queryByRole("note")).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "Field key" }));
    expect(screen.getByRole("dialog", { name: "Field key" })).toHaveTextContent(fieldViewHint("route"));
  });

  it("opens a neutral document on the full field without inventing an authoring alliance, and still offers each side", () => {
    useSettingsStore.setState({ defaultFieldFocus: "alliance" });
    render(<Harness alliance="neutral" />); canvas();
    expect(screen.getByRole("button", { name: "Full field" })).toHaveAttribute("aria-pressed", "true");
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
    fireEvent.click(screen.getByRole("button", { name: "Red side" }));
    expect(screen.getByRole("button", { name: "Red side" })).toHaveAttribute("aria-pressed", "true");
    expect(view.getTransform().pxToField(400, 400)).toEqual([12, 4]);
  });

  it("shows the other alliance's side of a blue document", () => {
    render(<Harness alliance="blue" />); canvas();
    fireEvent.click(screen.getByRole("button", { name: "Red side" }));
    expect(screen.getByRole("button", { name: "Red side" })).toHaveAttribute("aria-pressed", "true");
    expect(screen.getByRole("button", { name: "Blue side" })).toHaveAttribute("aria-pressed", "false");
    expect(view.getTransform().pxToField(400, 400)).toEqual([12, 4]);
  });

  it("floats one toolbar of view controls, in order", () => {
    render(<Harness extra={<FieldKeyToggle entries={[]} />} />); canvas();
    const bar = screen.getByRole("toolbar", { name: "View controls" });
    const names = [...bar.querySelectorAll("button, output")].map((el) => el.getAttribute("aria-label") ?? el.textContent);
    expect(names).toEqual(["Full field", "Blue side", "Red side", "Game pack overlays", "Field key", "Zoom out", "Field zoom", "Zoom in",
      "Fit path", "Pan", "Fullscreen"].filter((name) => name !== "Fullscreen" || document.fullscreenEnabled !== false));
    expect(screen.getByRole("button", { name: "Pan" })).toHaveAttribute("title", "Pan (Space)");
    expect(screen.getByRole("button", { name: "Fit path" })).toHaveAttribute("title", "Fit path (0)");
    expect(screen.getByRole("button", { name: "Game pack overlays" })).toHaveAttribute("title", "Show obstacles, terrain and regions");
    // the accent fill follows data-tool, and no view control is a tool: pressed, each takes the neutral toggle fill.
    expect(screen.getByRole("button", { name: "Game pack overlays" })).toHaveAttribute("aria-pressed", "true");
    expect(bar.querySelector("[data-tool]")).toBeNull();
  });

  it("toggles fullscreen on the field and follows the document leaving it", () => {
    const request = vi.fn(() => Promise.resolve());
    const exit = vi.fn(() => Promise.resolve());
    Object.defineProperty(HTMLElement.prototype, "requestFullscreen", { value: request, configurable: true });
    Object.defineProperty(document, "exitFullscreen", { value: exit, configurable: true });
    try {
      render(<div className="field-viewport"><Harness /></div>); canvas();
      const button = screen.getByRole("button", { name: "Fullscreen" });
      fireEvent.click(button);
      expect(request).toHaveBeenCalledTimes(1);
      const target = request.mock.instances[0] as unknown as Element;
      expect(target.classList.contains("field-viewport")).toBe(true);
      Object.defineProperty(document, "fullscreenElement", { value: target, configurable: true });
      act(() => { document.dispatchEvent(new Event("fullscreenchange")); });
      expect(button).toHaveAttribute("aria-pressed", "true");
      fireEvent.click(button);
      expect(exit).toHaveBeenCalledTimes(1);
      Object.defineProperty(document, "fullscreenElement", { value: null, configurable: true });
      act(() => { document.dispatchEvent(new Event("fullscreenchange")); });
      expect(button).toHaveAttribute("aria-pressed", "false");
    } finally {
      delete (HTMLElement.prototype as { requestFullscreen?: unknown }).requestFullscreen;
      delete (document as { exitFullscreen?: unknown }).exitFullscreen;
      delete (document as { fullscreenElement?: unknown }).fullscreenElement;
    }
  });

  it("changes only the local view and reapplies the saved default for another document", () => {
    const { rerender } = render(<Harness />); canvas();
    fireEvent.click(screen.getByRole("button", { name: "Blue side" }));
    expect(useSettingsStore.getState().defaultFieldFocus).toBe("full");
    expect(view.getTransform().pxToField(400, 400)).toEqual([4, 4]);
    rerender(<Harness points={[...route, { x: 6, y: 6 }]} />);
    expect(view.getTransform().pxToField(400, 400)).toEqual([4, 4]);
    rerender(<Harness id="another-path" />);
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
  });

  it("does not apply a changed default to an already open editor", () => {
    const { rerender } = render(<Harness />); canvas();
    act(() => useSettingsStore.getState().update({ defaultFieldFocus: "alliance" }));
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
    rerender(<Harness id="next" />);
    expect(view.getTransform().pxToField(400, 400)).toEqual([4, 4]);
  });

  it("refits alliance focus after the authoring alliance or field dimensions change", () => {
    useSettingsStore.setState({ defaultFieldFocus: "alliance" });
    const { rerender } = render(<Harness />); canvas();
    fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
    rerender(<Harness alliance="red" />);
    expect(view.getTransform().pxToField(400, 400)).toEqual([12, 4]);
    expect(screen.getByRole("button", { name: "Red side" })).toHaveAttribute("aria-pressed", "true");
    rerender(<Harness alliance="red" fieldLen={20} />);
    expect(view.getTransform().pxToField(400, 400)).toEqual([15, 4]);
  });

  it("returns the same transform until the camera, canvas or field changes", () => {
    const { rerender } = render(<Harness />); const c = canvas();
    const first = view.getTransform();
    expect(view.getTransform()).toBe(first);
    fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
    const zoomed = view.getTransform();
    expect(zoomed).not.toBe(first);
    expect(zoomed.scale).toBeCloseTo(first.scale * 1.25);
    expect(view.getTransform()).toBe(zoomed);
    c.width = 1600;
    expect(view.getTransform()).not.toBe(zoomed);
    rerender(<Harness fieldLen={20} />);
    const refit = view.getTransform();
    expect(refit.maxX).toBe(20);
    expect(view.getTransform()).toBe(refit);
  });

  it("zooms around the pointer and marks a manually adjusted view as custom", () => {
    render(<Harness />); const c = canvas();
    const before = view.getTransform().pxToField(250, 300);
    const event = new WheelEvent("wheel", { clientX: 260, clientY: 320, deltaY: -100, bubbles: true, cancelable: true });
    fireEvent(c, event);
    const after = view.getTransform().pxToField(250, 300);
    expect(event.defaultPrevented).toBe(true);
    expect(after[0]).toBeCloseTo(before[0], 8); expect(after[1]).toBeCloseTo(before[1], 8);
    expect(view.zoom).toBeGreaterThan(1);
    expect(screen.getByRole("button", { name: "Full field" })).toHaveAttribute("aria-pressed", "false");
    expect(edit).not.toHaveBeenCalled();
  });

  it.each([{ deltaY: -48, deltaMode: 0 }, { deltaY: -3, deltaMode: 1 }, { deltaY: -0.06, deltaMode: 2 }])("normalizes wheel delta units: %j", (delta) => {
    render(<Harness />); const c = canvas();
    fireEvent.wheel(c, { ...delta, clientX: 410, clientY: 420 });
    expect(view.zoom).toBeCloseTo(Math.exp(48 * 0.002));
  });

  it("supports trackpad pinch wheel events without modifying the document", () => {
    render(<Harness />); const c = canvas();
    fireEvent.wheel(c, { ctrlKey: true, deltaY: -100, clientX: 410, clientY: 420 });
    expect(view.zoom).toBeGreaterThan(1);
    expect(edit).not.toHaveBeenCalled(); expect(click).not.toHaveBeenCalled();
  });

  it("fits route points and recovers the full field with one control", () => {
    render(<Harness />); canvas();
    fireEvent.click(screen.getByRole("button", { name: "Fit path" }));
    expect(view.getTransform().pxToField(400, 400)).toEqual([3, 4]);
    expect(view.zoom).toBeGreaterThan(1);
    fireEvent.click(screen.getByRole("button", { name: "Full field" }));
    expect(view.zoom).toBe(1);
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
  });

  it("disables fit for an empty route and keeps zoom finite at its limits", () => {
    render(<Harness points={[]} />); const c = canvas();
    expect(screen.getByRole("button", { name: "Fit path" })).toBeDisabled();
    act(() => view.zoomBy(1e6));
    expect(screen.getByRole("button", { name: "Zoom in" })).toBeDisabled();
    act(() => view.zoomBy(1e-6));
    expect(screen.getByRole("button", { name: "Zoom out" })).toBeDisabled();
    const invalidWheel = new WheelEvent("wheel");
    Object.defineProperty(invalidWheel, "deltaY", { value: Infinity });
    fireEvent(c, invalidWheel);
    expect(view.zoom).toBe(0.5);
  });

  it("pans with the middle button without passing through edit or click handlers", () => {
    render(<Harness />); const c = canvas();
    pointer(c, "pointerdown", 410, 420, 1);
    pointer(c, "pointermove", 506, 468, 1);
    pointer(c, "pointerup", 506, 468, 1);
    fireEvent.click(c);
    expect(view.getTransform().pxToField(400, 400)).toEqual([6, 5]);
    expect(edit).not.toHaveBeenCalled(); expect(click).not.toHaveBeenCalled();
    expect(c.releasePointerCapture).toHaveBeenCalledWith(1);
    pointer(c, "pointerdown"); pointer(c, "pointerup"); fireEvent.click(c);
    expect(edit).toHaveBeenCalledTimes(1); expect(click).toHaveBeenCalledTimes(1);
  });

  it("uses left drag with Pan enabled, and Escape restores normal editing", () => {
    render(<Harness />); const c = canvas();
    fireEvent.click(screen.getByRole("button", { name: "Pan" }));
    pointer(c, "pointerdown"); pointer(c, "pointermove", 458, 420); pointer(c, "pointerup");
    expect(view.getTransform().pxToField(400, 400)[0]).toBe(7);
    expect(edit).not.toHaveBeenCalled();
    fireEvent.keyDown(c, { key: "Escape" });
    expect(screen.getByRole("button", { name: "Pan" })).toHaveAttribute("aria-pressed", "false");
    pointer(c, "pointerdown"); expect(edit).toHaveBeenCalledTimes(1);
  });

  it("does not let a second pointer hijack an active pan", () => {
    render(<Harness />); const c = canvas();
    pointer(c, "pointerdown", 410, 420, 1, 1);
    pointer(c, "pointermove", 700, 700, 0, 2);
    pointer(c, "pointerup", 700, 700, 0, 2);
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
    pointer(c, "pointermove", 458, 420, 1, 1);
    pointer(c, "pointerup", 458, 420, 1, 1);
    expect(view.getTransform().pxToField(400, 400)[0]).toBe(7);
  });

  it.each(["pointercancel", "lostpointercapture"])("ends a pan after %s", (event) => {
    render(<Harness />); const c = canvas();
    pointer(c, "pointerdown", 410, 420, 1);
    pointer(c, event, 410, 420, 1);
    pointer(c, "pointermove", 700, 700, 1);
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
  });

  it("ignores wheel zoom during an edit gesture and recovers after release outside the canvas", () => {
    render(<Harness />); const c = canvas();
    pointer(c, "pointerdown");
    fireEvent.wheel(c, { deltaY: -100, clientX: 410, clientY: 420 });
    expect(view.zoom).toBe(1);
    pointer(window, "pointerup");
    fireEvent.wheel(c, { deltaY: -100, clientX: 410, clientY: 420 });
    expect(view.zoom).toBeGreaterThan(1);
  });

  it("scopes keyboard zoom to the canvas and leaves browser zoom shortcuts alone", () => {
    render(<Harness />); const c = canvas();
    fireEvent.keyDown(window, { key: "+" });
    expect(view.zoom).toBe(1);
    const browser = new KeyboardEvent("keydown", { key: "+", ctrlKey: true, cancelable: true, bubbles: true });
    fireEvent(c, browser);
    expect(browser.defaultPrevented).toBe(false); expect(view.zoom).toBe(1);
    fireEvent.keyDown(c, { key: "+" }); expect(view.zoom).toBe(1.25);
    fireEvent.keyDown(c, { key: "-" }); expect(view.zoom).toBe(1);
    fireEvent.keyDown(c, { key: "0" }); expect(view.zoom).toBeGreaterThan(1);
  });

  it("removes gesture and keyboard handlers on unmount", () => {
    const { unmount } = render(<Harness />); const c = canvas();
    unmount();
    const event = new WheelEvent("wheel", { deltaY: -100, cancelable: true });
    fireEvent(c, event);
    expect(event.defaultPrevented).toBe(false);
  });

  it.each([0, 1])("Escape releases an active pan with mouse button %s", (button) => {
    render(<Harness />); const c = canvas();
    if (button === 0) fireEvent.click(screen.getByRole("button", { name: "Pan" }));
    pointer(c, "pointerdown", 410, 420, button);
    expect(document.activeElement).toBe(c);
    fireEvent.keyDown(c, { key: "Escape" });
    pointer(c, "pointermove", 600, 600, button);
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
    expect(c.releasePointerCapture).toHaveBeenCalledWith(1);
    expect(view.pan).toBe(false);
    expect(c.style.cursor).not.toBe("grabbing");
  });

  it("Escape can exit Pan while its toolbar button has keyboard focus", () => {
    render(<Harness />); canvas();
    const button = screen.getByRole("button", { name: "Pan" });
    button.focus(); fireEvent.click(button);
    fireEvent.keyDown(button, { key: "Escape" });
    expect(view.pan).toBe(false);
  });

  it("blocks focus and tool changes while an edit pointer is held", () => {
    render(<Harness />); const c = canvas();
    pointer(c, "pointerdown");
    fireEvent.click(screen.getByRole("button", { name: "Blue side" }));
    fireEvent.click(screen.getByRole("button", { name: "Pan" }));
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
    expect(view.pan).toBe(false);
    pointer(c, "pointerup");
    fireEvent.click(screen.getByRole("button", { name: "Blue side" }));
    expect(view.getTransform().pxToField(400, 400)).toEqual([4, 4]);
  });

  it("consumes every event from a second pointer during an edit", () => {
    render(<Harness />); const c = canvas();
    pointer(c, "pointerdown", 410, 420, 0, 1);
    pointer(c, "pointerdown", 600, 600, 0, 2);
    pointer(c, "pointermove", 600, 600, 0, 2);
    pointer(c, "pointerup", 600, 600, 0, 2);
    pointer(c, "lostpointercapture", 600, 600, 0, 2);
    expect(edit).toHaveBeenCalledTimes(1);
    expect(editMove).not.toHaveBeenCalled(); expect(editUp).not.toHaveBeenCalled();
    fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
    expect(view.zoom).toBe(1);
    pointer(c, "pointermove", 458, 420, 0, 1);
    pointer(c, "pointerup", 458, 420, 0, 1);
    expect(editMove).toHaveBeenCalledTimes(1); expect(editUp).toHaveBeenCalledTimes(1);
  });

  it("restores the cursor when a middle-button pan loses window focus", () => {
    render(<Harness />); const c = canvas();
    pointer(c, "pointerdown", 410, 420, 1);
    expect(c.style.cursor).toBe("grabbing");
    fireEvent.blur(window);
    expect(c.style.cursor).not.toBe("grabbing");
    pointer(c, "pointermove", 650, 650, 1);
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
  });

  it("suppresses the click after capture loss cancels a pan", () => {
    render(<Harness />); const c = canvas();
    pointer(c, "pointerdown", 410, 420, 1);
    pointer(c, "pointermove", 458, 420, 1);
    pointer(c, "lostpointercapture", 458, 420, 1);
    pointer(c, "pointerup", 458, 420, 1);
    fireEvent.click(c);
    expect(click).not.toHaveBeenCalled();
  });

  it("releases capture before switching document or authoring alliance", () => {
    const { rerender } = render(<Harness />); const c = canvas();
    pointer(c, "pointerdown", 410, 420, 0);
    rerender(<Harness alliance="red" />);
    expect(c.releasePointerCapture).toHaveBeenCalledWith(1);
    pointer(c, "pointerdown", 410, 420, 1);
    rerender(<Harness id="next" alliance="red" />);
    pointer(c, "pointermove", 600, 600, 1);
    expect(view.getTransform().pxToField(400, 400)).toEqual([8, 4]);
    expect(c.style.cursor).not.toBe("grabbing");
  });

  it("cancels active panning when viewport density or size changes", () => {
    let resize = () => {};
    const resizeObserver = vi.spyOn(window, "ResizeObserver").mockImplementation((callback) => {
      resize = () => callback([], {} as ResizeObserver);
      return { observe() {}, disconnect() {}, unobserve() {} };
    });
    const density = Object.getOwnPropertyDescriptor(window, "devicePixelRatio")!;
    try {
      const { unmount } = render(<Harness />); const c = canvas();
      pointer(c, "pointerdown", 410, 420, 1);
      c.width = 1600; c.height = 1600;
      Object.defineProperty(window, "devicePixelRatio", { value: 2, configurable: true });
      act(resize);
      expect(c.releasePointerCapture).toHaveBeenCalledWith(1);
      pointer(c, "pointermove", 600, 600, 1);
      expect(view.getTransform().pxToField(800, 800)).toEqual([8, 4]);
      expect(c.style.cursor).not.toBe("grabbing");
      unmount();
    } finally {
      resizeObserver.mockRestore(); Object.defineProperty(window, "devicePixelRatio", density);
    }
  });

  it("keeps an edit pointer's capture when the canvas resizes", () => {
    let resize = () => {};
    const resizeObserver = vi.spyOn(window, "ResizeObserver").mockImplementation((callback) => {
      resize = () => callback([], {} as ResizeObserver);
      return { observe() {}, disconnect() {}, unobserve() {} };
    });
    try {
      render(<Harness />); const c = canvas();
      pointer(c, "pointerdown", 410, 420, 0);
      expect(fieldEditHeld()).toBe(true);
      c.width = 760;
      act(resize);
      expect(c.releasePointerCapture).not.toHaveBeenCalled();
      pointer(c, "pointermove", 458, 420, 0);
      pointer(c, "pointerup", 458, 420, 0);
      expect(fieldEditHeld()).toBe(false);
      expect(editMove).toHaveBeenCalledTimes(1); expect(editUp).toHaveBeenCalledTimes(1);
    } finally {
      resizeObserver.mockRestore();
    }
  });
});
