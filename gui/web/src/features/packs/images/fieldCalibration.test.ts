import { describe, it, expect } from "vitest";
import { alignFromFieldCorners, fieldCornersFromAlign, calibrationScale, type FieldCorners } from "./fieldCalibration";

const LEN = 16.541, WID = 8.0693;
// the bundled 2026 render. PathPlanner ships this same 3508x1814 image and
// publishes its calibration: 200 px/m with a 0.5 m margin, so the field is
// inset exactly 100 px on every side.
const BUNDLED: FieldCorners = { imgW: 3508, imgH: 1814, left: 100, top: 100, right: 3408, bottom: 1714 };

describe("field calibration", () => {
  it("turns the bundled render's pixel box into its align rect", () => {
    const a = alignFromFieldCorners(BUNDLED, LEN, WID);
    // half a metre of surround on every side.
    expect(a.p0[0]).toBeCloseTo(-0.5, 3);
    expect(a.p0[1]).toBeCloseTo(-0.5, 3);
    // the whole picture covers 17.54 x 9.07 m.
    expect(a.p1[0] - a.p0[0]).toBeCloseTo(3508 / 200, 2);
    expect(a.p1[1] - a.p0[1]).toBeCloseTo(1814 / 200, 2);
  });

  it("round-trips: corners to align and back", () => {
    const back = fieldCornersFromAlign(alignFromFieldCorners(BUNDLED, LEN, WID), BUNDLED.imgW, BUNDLED.imgH, LEN, WID);
    for (const k of ["left", "top", "right", "bottom"] as const) expect(back[k]).toBeCloseTo(BUNDLED[k], 3);
  });

  it("an image that is exactly the field aligns to the field rect", () => {
    const a = alignFromFieldCorners({ imgW: 1000, imgH: 500, left: 0, top: 0, right: 1000, bottom: 500 }, LEN, WID);
    expect(a.p0).toEqual([0, 0]);
    expect(a.p1[0]).toBeCloseTo(LEN, 6);
    expect(a.p1[1]).toBeCloseTo(WID, 6);
  });

  it("reports the per-axis scale so a mistyped number shows up as skew", () => {
    expect(calibrationScale(BUNDLED, LEN, WID).skewPct).toBeLessThan(0.05);
    // A 20-pixel error on the right edge produces measurable skew.
    const off = calibrationScale({ ...BUNDLED, right: BUNDLED.right - 20 }, LEN, WID);
    expect(off.skewPct).toBeGreaterThan(0.4);
  });

  it("refuses to divide by a degenerate box", () => {
    const a = alignFromFieldCorners({ imgW: 100, imgH: 100, left: 50, top: 0, right: 50, bottom: 100 }, LEN, WID);
    expect(a).toEqual({ p0: [0, 0], p1: [LEN, WID] });
  });
});

describe("field calibration on a center-origin pack", () => {
  it("places the field's left and bottom edges at -L/2 and -W/2", () => {
    const corner = alignFromFieldCorners(BUNDLED, LEN, WID);
    const center = alignFromFieldCorners(BUNDLED, LEN, WID, "fieldCenter");
    expect(center.p0[0]).toBeCloseTo(corner.p0[0] - LEN / 2, 12);
    expect(center.p0[1]).toBeCloseTo(corner.p0[1] - WID / 2, 12);
    expect(center.p1[0]).toBeCloseTo(corner.p1[0] - LEN / 2, 12);
    expect(center.p1[1]).toBeCloseTo(corner.p1[1] - WID / 2, 12);
    expect(center.p0[0]).toBeCloseTo(-LEN / 2 - 0.5, 3);
    const whole = alignFromFieldCorners({ imgW: 1000, imgH: 500, left: 0, top: 0, right: 1000, bottom: 500 }, LEN, WID, "fieldCenter");
    expect(whole.p0).toEqual([-LEN / 2, -WID / 2]);
    expect(whole.p1[0]).toBeCloseTo(LEN / 2, 12);
    expect(whole.p1[1]).toBeCloseTo(WID / 2, 12);
    expect(alignFromFieldCorners({ ...BUNDLED, right: BUNDLED.left }, LEN, WID, "fieldCenter"))
      .toEqual({ p0: [-LEN / 2, -WID / 2], p1: [LEN / 2, WID / 2] });
  });

  it("round-trips: corners to align and back", () => {
    const align = alignFromFieldCorners(BUNDLED, LEN, WID, "fieldCenter");
    const back = fieldCornersFromAlign(align, BUNDLED.imgW, BUNDLED.imgH, LEN, WID, "fieldCenter");
    for (const k of ["left", "top", "right", "bottom"] as const) expect(back[k]).toBeCloseTo(BUNDLED[k], 6);
  });

  it("reads a corner-origin align rect back to the same pixels it came from", () => {
    const align = alignFromFieldCorners(BUNDLED, LEN, WID);
    expect(fieldCornersFromAlign(align, BUNDLED.imgW, BUNDLED.imgH, LEN, WID, "alwaysBlue"))
      .toEqual(fieldCornersFromAlign(align, BUNDLED.imgW, BUNDLED.imgH, LEN, WID));
  });
});
