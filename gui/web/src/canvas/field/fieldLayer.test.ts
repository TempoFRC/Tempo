import { beforeEach, expect, it, vi } from "vitest";
import { createFieldLayer } from "./fieldLayer";
import { drawFieldBackdrop } from "./fieldRender";
import { makeTransform } from "../view/transform";
import { cameraTransform } from "../view/fieldCamera";
import { packDocView, usePackStore, type PackDoc } from "../../features/packs/packStore";
import { useSettingsStore } from "../../features/settings/settingsStore";

vi.mock("./fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("../../features/packs/packStore", async (original) => ({ ...await original<typeof import("../../features/packs/packStore")>(), packDocView: vi.fn() }));

const pack = (id = "field"): PackDoc => ({ id, toml: "", createdAt: 0, updatedAt: 0 });
const transform = () => makeTransform(800, 600, 16, 8, 16);
const setup = () => {
  const canvas = document.createElement("canvas");
  const layer = createFieldLayer(canvas, { background: "#0b0b0b" });
  return { canvas, layer, draw: () => layer.draw(800, 600, transform(), 16, 8, 1) };
};

beforeEach(() => {
  vi.mocked(drawFieldBackdrop).mockClear();
  vi.mocked(packDocView).mockReset(); vi.mocked(packDocView).mockReturnValue(null);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
});

it("reuses a bitmap for equivalent transforms without reparsing its pack", () => {
  usePackStore.setState({ packs: { field: pack() }, activePackId: "field" });
  const { draw, canvas } = setup();
  expect(draw()).toBe(true);
  expect(draw()).toBe(false);
  expect(draw()).toBe(false);
  expect(canvas.width).toBe(800); expect(canvas.height).toBe(600);
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
  expect(packDocView).toHaveBeenCalledOnce();
});

it.each(["geometry", "image source", "alignment", "opacity", "active pack", "pack deletion"])("invalidates after %s changes", (change) => {
  const doc = pack();
  usePackStore.setState({ packs: { field: doc }, activePackId: "field" });
  const { draw } = setup(); draw();
  const image = { dataUrl: "/field.png", align: { p0: [0, 0] as [number, number], p1: [16, 8] as [number, number] } };
  if (change === "geometry") usePackStore.getState().setPackToml("field", "[field]\nlengthM=16\nwidthM=8");
  if (change === "image source") usePackStore.getState().setFieldImage("field", image);
  if (change === "alignment") usePackStore.getState().setFieldImage("field", { ...image, align: { p0: [-1, -1], p1: [17, 9] } });
  if (change === "opacity") usePackStore.getState().setFieldImage("field", { ...image, opacity: 0.2 });
  if (change === "active pack") usePackStore.setState({ packs: { field: doc, other: pack("other") }, activePackId: "other" });
  if (change === "pack deletion") usePackStore.getState().deletePack("field");
  expect(draw()).toBe(true); expect(draw()).toBe(false);
  expect(drawFieldBackdrop).toHaveBeenCalledTimes(2);
});

it("ignores edits to an inactive pack and unrelated settings", () => {
  usePackStore.setState({ packs: { field: pack(), other: pack("other") }, activePackId: "field" });
  const { draw } = setup(); draw();
  usePackStore.getState().renamePack("other", "Practice");
  useSettingsStore.setState({ units: "in" });
  expect(draw()).toBe(false);
});

it.each([
  { width: 1200 }, { height: 700 }, { dpr: 2 }, { fieldLen: 20 }, { fieldWid: 9 },
  { camera: { x: 8, y: 4, zoom: 2 } }, { camera: { x: 4, y: 4, zoom: 1 } },
  { origin: "fieldCenter" as const },
])("invalidates canvas or camera changes: %j", (change) => {
  const { draw, layer } = setup(); draw();
  const { width = 800, height = 600, dpr = 1, fieldLen = 16, fieldWid = 8, camera, origin } = change;
  const t = camera ? cameraTransform({ width, height, fieldLen, fieldWid, margin: 16 }, camera)
    : makeTransform(width, height, fieldLen, fieldWid, 16 * dpr, origin);
  expect(layer.draw(width, height, t, fieldLen, fieldWid, dpr)).toBe(true);
  expect(layer.draw(width, height, t, fieldLen, fieldWid, dpr)).toBe(false);
});

it("repaints after decoding an image or restoring its canvas context", () => {
  const { draw, canvas } = setup(); draw();
  vi.mocked(drawFieldBackdrop).mock.lastCall![2]!.onImageReady!();
  expect(draw()).toBe(true); expect(draw()).toBe(false);
  canvas.dispatchEvent(new Event("contextrestored"));
  expect(draw()).toBe(true);
});

it("keeps overlay visibility in the bitmap identity", () => {
  const { draw } = setup(); draw();
  useSettingsStore.setState({ showFieldOverlays: false });
  expect(draw()).toBe(true);
  expect(vi.mocked(drawFieldBackdrop).mock.lastCall![2]).toMatchObject({ showOverlays: false });
});

it("restores the field stroke caps after resizing its backing bitmap", () => {
  const canvas = document.createElement("canvas");
  const layer = createFieldLayer(canvas, { lineCap: "round" });
  layer.draw(800, 600, transform(), 16, 8, 1);
  expect(vi.mocked(drawFieldBackdrop).mock.lastCall![0].lineCap).toBe("round");
  canvas.getContext("2d")!.lineCap = "butt";
  layer.draw(1600, 1200, makeTransform(1600, 1200, 16, 8, 32), 16, 8, 2);
  expect(vi.mocked(drawFieldBackdrop).mock.lastCall![0].lineCap).toBe("round");
});

it("releases its bitmap and ignores deferred image callbacks after disposal", () => {
  const { draw, canvas, layer } = setup(); draw();
  const ready = vi.mocked(drawFieldBackdrop).mock.lastCall![2]!.onImageReady!;
  layer.dispose(); ready(); canvas.dispatchEvent(new Event("contextrestored"));
  expect(draw()).toBe(false);
  expect(canvas.width).toBe(0); expect(canvas.height).toBe(0);
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
});

it("draws the field image dimmed while routes are drawn, and again when that changes", () => {
  const canvas = document.createElement("canvas");
  const layer = createFieldLayer(canvas);
  expect(layer.draw(800, 600, transform(), 16, 8, 1, false)).toBe(true);
  expect(layer.draw(800, 600, transform(), 16, 8, 1, true)).toBe(true);
  expect(vi.mocked(drawFieldBackdrop).mock.lastCall![2]).toMatchObject({ dimImage: true });
  expect(layer.draw(800, 600, transform(), 16, 8, 1, true)).toBe(false);
});

it("repaints when the colour theme changes", async () => {
  const { useColorStore } = await import("../../features/colors/colorStore");
  const { draw } = setup(); draw();
  expect(draw()).toBe(false);
  try {
    useColorStore.getState().choose("deuteranopia");
    expect(draw()).toBe(true);
    expect(draw()).toBe(false);
  } finally { useColorStore.getState().choose("default"); }
});
