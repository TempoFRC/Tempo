import { describe, it, expect } from "vitest";
import { alignFromFieldCorners, calibrationScale } from "./fieldCalibration";

// Published field renders and their calibrations, with field dimensions from
// WPILib's AprilTag layout for each season. Four images have no margin; one
// has a half-metre surround. Calibration uses the four field-boundary coordinates.
const CASES = [
  { name: "2022 Rapid React", imgW: 3240, imgH: 1620, pxPerM: 196.85, marginM: 0, len: 16.4592, wid: 8.2296 },
  { name: "2023 Charged Up", imgW: 3256, imgH: 1578, pxPerM: 196.85, marginM: 0, len: 16.5418, wid: 8.0137 },
  { name: "2024 Crescendo", imgW: 3256, imgH: 1616, pxPerM: 196.85, marginM: 0, len: 16.541, wid: 8.211 },
  { name: "2025 Reefscape", imgW: 3510, imgH: 1610, pxPerM: 200, marginM: 0, len: 17.548, wid: 8.052 },
  { name: "2026 Rebuilt", imgW: 3508, imgH: 1814, pxPerM: 200, marginM: 0.5, len: 16.541, wid: 8.069 },
];

describe.each(CASES)("$name", ({ imgW, imgH, pxPerM, marginM, len, wid }) => {
  const inset = marginM * pxPerM;
  const corners = { imgW, imgH, left: inset, top: inset, right: imgW - inset, bottom: imgH - inset };

  it("the published pixel box agrees with the season's real field size", () => {
    expect((corners.right - corners.left) / pxPerM).toBeCloseTo(len, 1);
    expect((corners.bottom - corners.top) / pxPerM).toBeCloseTo(wid, 1);
  });

  it("keeps the difference between horizontal and vertical scales below 0.5%", () => {
    expect(calibrationScale(corners, len, wid).skewPct).toBeLessThan(0.5);
  });

  it("places the image's corners the margin away from the field", () => {
    const a = alignFromFieldCorners(corners, len, wid);
    expect(a.p0[0]).toBeCloseTo(-marginM, 2);
    expect(a.p0[1]).toBeCloseTo(-marginM, 2);
    expect(a.p1[0]).toBeCloseTo(len + marginM, 2);
    expect(a.p1[1]).toBeCloseTo(wid + marginM, 2);
    // the whole picture, surround included, is what gets drawn.
    expect(a.p1[0] - a.p0[0]).toBeCloseTo(imgW / pxPerM, 2);
    expect(a.p1[1] - a.p0[1]).toBeCloseTo(imgH / pxPerM, 2);
  });
});
