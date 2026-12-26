import { describe, expect, it } from "vitest";
import { makeTransform } from "./transform";
import { cameraTransform, constrainFieldCamera, fitFieldCamera, fitPointsCamera, panFieldCamera, zoomFieldCamera, type CameraFrame } from "./fieldCamera";

const frame: CameraFrame = { width: 800, height: 800, fieldLen: 16, fieldWid: 8, margin: 16 };

describe("field camera", () => {
  it("preserves the existing full-field transform and physical bounds", () => {
    const f = { ...frame, height: 400 };
    const old = makeTransform(f.width, f.height, f.fieldLen, f.fieldWid, f.margin);
    const t = cameraTransform(f, fitFieldCamera(f));
    expect(t.scale).toBe(old.scale);
    for (const p of [[0, 0], [8, 4], [16, 8]] as [number, number][]) expect(t.fieldToPx(...p)).toEqual(old.fieldToPx(...p));
    expect(t).toMatchObject({ minX: 0, maxX: 16, minY: 0, maxY: 8 });
  });

  it.each(["blue", "red"] as const)("fits the %s half without reflecting coordinates", (alliance) => {
    const camera = fitFieldCamera(frame, "alliance", alliance);
    const t = cameraTransform(frame, camera);
    expect(camera.zoom).toBe(2);
    expect(t.fieldToPx(alliance === "blue" ? 4 : 12, 4)).toEqual([400, 400]);
    const [x, y] = t.pxToField(...t.fieldToPx(6, 7));
    expect(x).toBeCloseTo(6); expect(y).toBeCloseTo(7);
    expect(t.fieldToPx(6, 7)[0]).toBeGreaterThan(t.fieldToPx(5, 7)[0]);
    expect(t.maxX).toBe(16);
  });

  it("keeps the fitted field inside a taller margin above and below, at the fit's own 100%", () => {
    // 800 x 400 fits 16 m x 8 m by height: 368 px tall at a 16 px margin, 288 px at 56 px.
    const f = { ...frame, height: 400, marginY: 56 };
    const camera = fitFieldCamera(f);
    const t = cameraTransform(f, camera);
    expect(camera.zoom).toBe(1);
    expect(t.fieldToPx(0, 8)[1]).toBeCloseTo(56);
    expect(t.fieldToPx(0, 0)[1]).toBeCloseTo(344);
    // a frame bound by its width keeps the side margin's fit: (400 - 2 x 16) / 16.
    const wide = { ...frame, width: 400, height: 800, marginY: 56 };
    expect(cameraTransform(wide, fitFieldCamera(wide)).scale).toBe(23);
  });

  it("uses full field for neutral authoring and supports centered field origins", () => {
    expect(fitFieldCamera(frame, "alliance", "neutral")).toEqual(fitFieldCamera(frame));
    const centered = { ...frame, origin: "fieldCenter" as const };
    expect(fitFieldCamera(centered, "alliance", "blue").x).toBe(-4);
    expect(fitFieldCamera(centered, "alliance", "red").x).toBe(4);
    expect(cameraTransform(centered, fitFieldCamera(centered)).pxToField(400, 400)).toEqual([0, 0]);
  });

  it("keeps the field point under the cursor fixed while zooming", () => {
    const camera = fitFieldCamera(frame);
    const anchor: [number, number] = [250, 510];
    const before = cameraTransform(frame, camera).pxToField(...anchor);
    const after = cameraTransform(frame, zoomFieldCamera(frame, camera, 1.6, anchor)).pxToField(...anchor);
    expect(after[0]).toBeCloseTo(before[0], 10); expect(after[1]).toBeCloseTo(before[1], 10);
  });

  it("moves the drawing with the pan gesture at the current scale", () => {
    const camera = fitFieldCamera(frame, "alliance", "red");
    const before = cameraTransform(frame, camera).fieldToPx(12, 4);
    const after = cameraTransform(frame, panFieldCamera(frame, camera, 60, -40)).fieldToPx(12, 4);
    expect(after[0] - before[0]).toBeCloseTo(60); expect(after[1] - before[1]).toBeCloseTo(-40);
  });

  it("clamps zoom and pan and rejects nonfinite input", () => {
    const camera = fitFieldCamera(frame);
    expect(zoomFieldCamera(frame, camera, 1e9, [400, 400]).zoom).toBe(8);
    expect(zoomFieldCamera(frame, camera, 1e-9, [400, 400]).zoom).toBe(0.5);
    expect(panFieldCamera(frame, camera, 1e9, -1e9)).toMatchObject({ x: 0, y: 0 });
    expect(zoomFieldCamera(frame, camera, NaN, [400, 400])).toEqual(camera);
    expect(zoomFieldCamera(frame, camera, 2, [Infinity, 400])).toEqual(camera);
    expect(panFieldCamera(frame, camera, NaN, 0)).toEqual(camera);
    expect(constrainFieldCamera(frame, { x: NaN, y: Infinity, zoom: NaN })).toEqual(camera);
  });

  it("fits all waypoints with padding, including a single-point path", () => {
    const points = [{ x: 2, y: 3 }, { x: 4, y: 6 }];
    const camera = fitPointsCamera(frame, points);
    const t = cameraTransform(frame, camera);
    expect(camera.zoom).toBeGreaterThan(1);
    for (const p of points) {
      const [x, y] = t.fieldToPx(p.x, p.y);
      expect(x).toBeGreaterThan(frame.margin); expect(x).toBeLessThan(frame.width - frame.margin);
      expect(y).toBeGreaterThan(frame.margin); expect(y).toBeLessThan(frame.height - frame.margin);
    }
    expect(fitPointsCamera(frame, [{ x: 2, y: 3 }])).toMatchObject({ x: 2, y: 3, zoom: 8 });
    expect(fitPointsCamera(frame, [{ x: NaN, y: 0 }])).toEqual(fitFieldCamera(frame));
    expect(fitPointsCamera(frame, [])).toEqual(fitFieldCamera(frame));
  });

  it.each([1, 1.25, 2, 3])("keeps inverse transforms and gesture distances consistent at DPR %s", (dpr) => {
    const f = { ...frame, width: frame.width * dpr, height: frame.height * dpr, margin: frame.margin * dpr };
    const camera = panFieldCamera(f, fitFieldCamera(f, "alliance"), 25 * dpr, 10 * dpr);
    const t = cameraTransform(f, zoomFieldCamera(f, camera, 1.4, [360 * dpr, 400 * dpr]));
    const point = t.pxToField(...t.fieldToPx(3.125, 4.812));
    expect(point[0]).toBeCloseTo(3.125, 10); expect(point[1]).toBeCloseTo(4.812, 10);
    expect(camera.x).toBeCloseTo(4 - 25 / 96, 10);
  });
});
