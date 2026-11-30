import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { render } from "@testing-library/react";
import { FieldThumb } from "./FieldThumb";
import { usePackStore, packDocFromGamePack } from "../packs/packStore";
import { PRESETS } from "../packs/presets";
import * as fieldRender from "../../canvas/field/fieldRender";
import type { Waypoint } from "../paths/pathEditorStore";

const WPS: Waypoint[] = [
  { x: 1, y: 1, heading: { fixedRad: 0 } },
  { x: 3, y: 2, heading: "any" },
];

beforeEach(() => usePackStore.setState(usePackStore.getInitialState(), true));
afterEach(() => vi.restoreAllMocks());

function drawingTrace() {
  const context = document.createElement("canvas").getContext("2d")!;
  const moveTo = vi.spyOn(context, "moveTo");
  const lineTo = vi.spyOn(context, "lineTo");
  const stroke = vi.spyOn(context, "stroke");
  const arc = vi.spyOn(context, "arc");
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
  vi.spyOn(fieldRender, "drawFieldBackdrop").mockImplementation(() => {});
  return { moveTo, lineTo, stroke, arc };
}

test("renders a canvas without a planner", () => {
  const { container } = render(<FieldThumb waypoints={WPS} fieldLen={16.541} fieldWid={8.069} />);
  expect(container.querySelector("canvas")).not.toBeNull();
});

test("renders with empty waypoints and with samples", () => {
  const { container, rerender } = render(<FieldThumb waypoints={[]} fieldLen={16} fieldWid={8} />);
  expect(container.querySelector("canvas")).not.toBeNull();
  rerender(<FieldThumb waypoints={[]} fieldLen={16} fieldWid={8} samples={[0, 2, 2, 0, 1, 0.5, 4, 3, 0, 1]} />);
  expect(container.querySelector("canvas")).not.toBeNull();
});

test("draws each route separately without connectors across paths", () => {
  const trace = drawingTrace();
  const { getByRole } = render(<FieldThumb fieldLen={16} fieldWid={8} routes={[
    { waypoints: [{ x: 1, y: 1 }, { x: 3, y: 2 }] },
    { waypoints: [{ x: 8, y: 4 }, { x: 10, y: 6 }] },
  ]} label="Auto paths" />);
  expect(getByRole("img", { name: "Auto paths" })).toBeInTheDocument();
  expect(trace.moveTo).toHaveBeenCalledTimes(2);
  expect(trace.lineTo).toHaveBeenCalledTimes(2);
  expect(trace.stroke).toHaveBeenCalledTimes(2);
  expect(trace.arc).toHaveBeenCalledTimes(4);
});

test("unplanned home routes show authored waypoints without inventing a connecting line", () => {
  const trace = drawingTrace();
  render(<FieldThumb fieldLen={16} fieldWid={8} routes={[
    { waypoints: WPS, samples: null, connectWaypoints: false },
  ]} />);
  expect(trace.lineTo).not.toHaveBeenCalled();
  expect(trace.stroke).not.toHaveBeenCalled();
  expect(trace.arc).toHaveBeenCalledTimes(WPS.length);
});

test("cached samples draw the planned curve and react to replacement geometry", () => {
  const trace = drawingTrace();
  const { rerender } = render(<FieldThumb fieldLen={16} fieldWid={8} routes={[
    { waypoints: WPS, samples: [0, 1, 1, 0, 0, 1, 2, 4, 0, 2, 2, 3, 2, 0, 0] },
  ]} />);
  expect(trace.lineTo).toHaveBeenCalledTimes(2);
  trace.lineTo.mockClear();
  rerender(<FieldThumb fieldLen={16} fieldWid={8} routes={[{ waypoints: WPS }]} />);
  expect(trace.lineTo).toHaveBeenCalledTimes(1);
});

test.each([
  { samples: [0, 1, 1, 0, 0, 1, 2, NaN, 0, 2, 2, 3, 2, 0, 0] },
  { samples: [0, 1, 1, 0, 0, 1, 2, 4, 0, 2, 2] },
])("malformed cached samples fall back to the authored waypoints", ({ samples }) => {
  const trace = drawingTrace();
  render(<FieldThumb fieldLen={16} fieldWid={8} waypoints={WPS} samples={samples} />);
  expect(trace.lineTo).toHaveBeenCalledTimes(1);
});

test("a supplied pack overrides the active workspace backdrop", () => {
  const spy = vi.spyOn(fieldRender, "drawFieldBackdrop");
  const active = structuredClone(PRESETS[0]);
  usePackStore.setState({ packs: { [active.id]: packDocFromGamePack(active) }, activePackId: active.id });
  const pack = { ...active, id: "supplied-pack" };
  render(<FieldThumb waypoints={WPS} fieldLen={pack.fieldLen} fieldWid={pack.fieldWid} pack={pack} />);
  expect(spy.mock.calls[0][2]?.pack?.id).toBe("supplied-pack");
});

test("home previews keep the field image but omit all game-pack overlays", () => {
  const spy = vi.spyOn(fieldRender, "drawFieldBackdrop");
  const pk = structuredClone(PRESETS[0]);
  usePackStore.setState({ packs: { [pk.id]: packDocFromGamePack(pk) }, activePackId: pk.id });
  render(<FieldThumb waypoints={WPS} fieldLen={16.541} fieldWid={8.069} />);
  expect(spy).toHaveBeenCalled();
  const [, , opts] = spy.mock.calls[0];
  expect(opts?.pack?.id).toBe(pk.id);
  expect(opts?.detail).toBe("thumb");
  expect(opts?.showOverlays).toBe(false);
  spy.mockRestore();
});

test("no active pack -> backdrop is drawn packless (plain panel)", () => {
  const spy = vi.spyOn(fieldRender, "drawFieldBackdrop");
  render(<FieldThumb waypoints={WPS} fieldLen={16.541} fieldWid={8.069} />);
  expect(spy).toHaveBeenCalled();
  expect(spy.mock.calls[0][2]?.pack).toBeNull();
  spy.mockRestore();
});

test("resizes its backing bitmap with the parent while retaining fluid CSS dimensions", () => {
  let refresh = () => {};
  const disconnect = vi.fn();
  vi.stubGlobal("ResizeObserver", class {
    constructor(callback: () => void) { refresh = callback; }
    observe() {}
    disconnect = disconnect;
  });
  vi.stubGlobal("devicePixelRatio", 2);
  try {
    const { container, unmount } = render(<FieldThumb waypoints={WPS} fieldLen={16} fieldWid={8} />);
    const canvas = container.querySelector("canvas")!;
    Object.defineProperty(container, "clientWidth", { configurable: true, value: 360 });
    Object.defineProperty(container, "clientHeight", { configurable: true, value: 180 });
    refresh();
    expect(canvas.width).toBe(720);
    expect(canvas.height).toBe(360);
    expect(canvas.style.width).toBe("100%");
    expect(canvas.style.height).toBe("100%");
    Object.defineProperty(container, "clientWidth", { configurable: true, value: 240 });
    refresh();
    expect(canvas.width).toBe(480);
    unmount();
    expect(disconnect).toHaveBeenCalledOnce();
    refresh();
    expect(canvas.width).toBe(480);
  } finally {
    vi.unstubAllGlobals();
  }
});
