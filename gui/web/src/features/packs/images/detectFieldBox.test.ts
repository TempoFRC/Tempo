import { readFileSync } from "node:fs";
import { bundledFieldImagePath } from "../../../test/paths";
import { inflateSync } from "node:zlib";
import { describe, it, expect } from "vitest";
import { detectFieldBounds, type FieldBox, type Pixels } from "./detectFieldBox";
import { alignFromFieldCorners } from "./fieldCalibration";
import { BUILTIN_FIELD_2026_CORNERS } from "./fieldImages";

function picture(width: number, height: number, background: [number, number, number, number] = [0, 0, 0, 0]): Pixels {
  const data = new Uint8ClampedArray(width * height * 4);
  for (let i = 0; i < data.length; i += 4) data.set(background, i);
  return { data, width, height };
}

function paint(p: Pixels, box: FieldBox, color: [number, number, number, number]) {
  for (let y = box.top; y < box.bottom; y++) {
    for (let x = box.left; x < box.right; x++) {
      const i = (y * p.width + x) * 4;
      for (let c = 0; c < 4; c++) p.data[i + c] = color[c];
    }
  }
}

function wall(p: Pixels, outer: FieldBox, thickness = 4, color: [number, number, number, number] = [240, 240, 240, 255]) {
  paint(p, { ...outer, bottom: outer.top + thickness }, color);
  paint(p, { ...outer, top: outer.bottom - thickness }, color);
  paint(p, { ...outer, right: outer.left + thickness }, color);
  paint(p, { ...outer, left: outer.right - thickness }, color);
}

const FIELD = { left: 50, top: 40, right: 450, bottom: 240 };
const OUTER = { left: 46, top: 36, right: 454, bottom: 244 };

function outpostPicture(background?: [number, number, number, number]) {
  const p = picture(500, 280, background);
  wall(p, OUTER);
  wall(p, { left: 20, top: 200, right: 50, bottom: 230 }, 2);
  wall(p, { left: 450, top: 50, right: 480, bottom: 80 }, 2);
  paint(p, { left: 248, top: 40, right: 252, bottom: 240 }, [240, 240, 240, 255]);
  return p;
}

/** decode the bundled non-interlaced RGBA PNG without a browser canvas. */
function bundledPixels(): Pixels {
  const file = readFileSync(bundledFieldImagePath);
  expect(file.subarray(0, 8)).toEqual(Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]));
  const width = file.readUInt32BE(16), height = file.readUInt32BE(20);
  expect([file[24], file[25], file[28]]).toEqual([8, 6, 0]);
  const chunks: Buffer[] = [];
  for (let i = 8; i < file.length;) {
    const size = file.readUInt32BE(i);
    if (file.toString("ascii", i + 4, i + 8) === "IDAT") chunks.push(file.subarray(i + 8, i + 8 + size));
    i += size + 12;
  }
  const raw = inflateSync(Buffer.concat(chunks));
  const stride = width * 4;
  expect(raw.length).toBe((stride + 1) * height);
  const data = new Uint8ClampedArray(width * height * 4);
  for (let y = 0; y < height; y++) {
    const filter = raw[y * (stride + 1)];
    expect(filter).toBeLessThanOrEqual(4);
    for (let x = 0; x < stride; x++) {
      const i = y * stride + x;
      const left = x >= 4 ? data[i - 4] : 0;
      const up = y > 0 ? data[i - stride] : 0;
      const corner = y > 0 && x >= 4 ? data[i - stride - 4] : 0;
      const prediction = left + up - corner;
      const a = Math.abs(prediction - left), b = Math.abs(prediction - up), c = Math.abs(prediction - corner);
      const paeth = a <= b && a <= c ? left : b <= c ? up : corner;
      const adjustment = [0, left, up, Math.floor((left + up) / 2), paeth][filter];
      data[i] = (raw[y * (stride + 1) + 1 + x] + adjustment) & 255;
    }
  }
  return { width, height, data };
}

describe("field wall detection", () => {
  it("uses the playable walls instead of short structures outside them", () => {
    expect(detectFieldBounds(outpostPicture(), 16, 8)).toEqual({ box: FIELD, method: "walls" });
  });

  it("does not recenter the field around an asymmetric outpost", () => {
    const p = picture(500, 280);
    wall(p, OUTER);
    wall(p, { left: 10, top: 190, right: 50, bottom: 235 }, 2);
    expect(detectFieldBounds(p, 16, 8)?.box).toEqual(FIELD);
  });

  it("retains the image outside the calibrated field", () => {
    const p = outpostPicture();
    const result = detectFieldBounds(p, 16, 8)!;
    const align = alignFromFieldCorners({ imgW: p.width, imgH: p.height, ...result.box }, 16, 8);
    expect(align.p0).toEqual([-2, -1.6]);
    expect(align.p1[0]).toBe(18);
    expect(align.p1[1]).toBeCloseTo(9.6);
  });

  it("ignores RGB values hidden by zero alpha", () => {
    const p = outpostPicture();
    for (let i = 0; i < p.data.length; i += 4) {
      if (p.data[i + 3] === 0) p.data[i] = p.data[i + 1] = p.data[i + 2] = 255;
    }
    expect(detectFieldBounds(p, 16, 8)?.box).toEqual(FIELD);
  });

  it.each([[0, 0, 0, 255], [25, 25, 25, 255]] as [number, number, number, number][])("finds light walls on opaque dark backgrounds %j", (...background) => {
    expect(detectFieldBounds(outpostPicture(background), 16, 8)?.box).toEqual(FIELD);
  });

  it("finds dark walls on a white background", () => {
    const p = picture(500, 280, [255, 255, 255, 255]);
    wall(p, OUTER, 4, [20, 20, 20, 255]);
    expect(detectFieldBounds(p, 16, 8)?.box).toEqual(FIELD);
  });

  it.each([
    { width: 324, height: 162, lengthM: 16.4592, widthM: 8.2296 },
    { width: 326, height: 162, lengthM: 16.541, widthM: 8.211 },
    { width: 351, height: 161, lengthM: 17.548, widthM: 8.052 },
  ])("keeps a no-margin field whose perimeter and dimensions match $width by $height", ({ width, height, lengthM, widthM }) => {
    const p = picture(width, height);
    wall(p, { left: 0, top: 0, right: width, bottom: height }, 2, [204, 204, 204, 255]);
    expect(detectFieldBounds(p, lengthM, widthM)).toEqual({ box: { left: 0, top: 0, right: width, bottom: height }, method: "full-image" });
  });

  it("does not treat a matching image aspect ratio as evidence of field bounds", () => {
    const p = picture(500, 250);
    wall(p, { left: 46, top: 21, right: 454, bottom: 229 });
    expect(detectFieldBounds(p, 16, 8)?.box).toEqual({ left: 50, top: 25, right: 450, bottom: 225 });
  });

  it("detects the same walls when the pack's physical dimensions disagree", () => {
    expect(detectFieldBounds(outpostPicture(), 16, 6)).toEqual({ box: FIELD, method: "walls" });
  });

  it.each([0, 30])("finds a chamfered perimeter with %i pixels of surrounding image", (padding) => {
    const width = 351, height = 161;
    const p = picture(width + 2 * padding, height + 2 * padding);
    const gray: [number, number, number, number] = [204, 204, 204, 255];
    const vertices = [[35, 0], [width - 35, 0], [width - 1, 26], [width - 1, height - 27],
      [width - 35, height - 1], [35, height - 1], [0, height - 27], [0, 26]];
    for (let i = 0; i < vertices.length; i++) {
      const [x, y] = vertices[i], [nx, ny] = vertices[(i + 1) % vertices.length];
      const steps = Math.max(Math.abs(nx - x), Math.abs(ny - y));
      for (let step = 0; step <= steps; step++) {
        const px = Math.round(x + (nx - x) * step / steps) + padding;
        const py = Math.round(y + (ny - y) * step / steps) + padding;
        paint(p, { left: px, top: py, right: px + 1, bottom: py + 1 }, gray);
      }
    }
    const detected = detectFieldBounds(p, 16.541, 8.0693);
    expect(detected).toEqual(padding === 0
      ? { box: { left: 0, top: 0, right: width, bottom: height }, method: "full-image" }
      : { box: { left: padding + 1, top: padding + 1, right: padding + width - 1, bottom: padding + height - 1 }, method: "walls" });
    expect(detectFieldBounds(p, 17.548, 8.052)).toEqual(detected);
  });

  it("requires manual calibration when one wall is missing", () => {
    const p = picture(500, 280);
    wall(p, OUTER);
    paint(p, { left: 450, top: 36, right: 454, bottom: 244 }, [0, 0, 0, 0]);
    expect(detectFieldBounds(p, 16, 8)).toBeNull();
  });

  it("rejects competing rectangles with the same aspect ratio", () => {
    const p = picture(500, 280);
    wall(p, OUTER);
    wall(p, { left: 76, top: 51, right: 424, bottom: 229 });
    expect(detectFieldBounds(p, 16, 8)).toBeNull();
  });

  it("does not mistake long internal markings for a connected perimeter", () => {
    const p = picture(400, 200);
    wall(p, { left: 0, top: 0, right: 400, bottom: 200 }, 2);
    paint(p, { left: 44, top: 20, right: 46, bottom: 200 }, [240, 240, 240, 255]);
    paint(p, { left: 354, top: 20, right: 356, bottom: 200 }, [240, 240, 240, 255]);
    expect(detectFieldBounds(p, 16, 8)).toEqual({ box: { left: 0, top: 0, right: 400, bottom: 200 }, method: "full-image" });
  });

  it("retains walls with short occlusions between supported corner runs", () => {
    const p = picture(400, 200);
    wall(p, { left: 0, top: 0, right: 400, bottom: 200 }, 2);
    for (const left of [0, 398]) for (const top of [20, 60]) {
      paint(p, { left, top, right: left + 2, bottom: top + 15 }, [110, 110, 110, 255]);
    }
    expect(detectFieldBounds(p, 16, 8)).toEqual({ box: { left: 0, top: 0, right: 400, bottom: 200 }, method: "full-image" });
  });

  it("does not identify a solid block or blank image as a perimeter", () => {
    expect(detectFieldBounds(picture(400, 200, [200, 200, 200, 255]), 16, 8)).toBeNull();
    expect(detectFieldBounds(picture(400, 200), 16, 8)).toBeNull();
  });

  it("rejects invalid pixel buffers and physical dimensions", () => {
    const p = outpostPicture();
    for (const value of [0, -1, NaN, Infinity]) {
      expect(detectFieldBounds(p, value, 8)).toBeNull();
      expect(detectFieldBounds(p, 16, value)).toBeNull();
    }
    expect(detectFieldBounds({ ...p, data: [] }, 16, 8)).toBeNull();
    expect(detectFieldBounds({ ...p, width: Infinity }, 16, 8)).toBeNull();
    expect(detectFieldBounds({ ...p, height: 10.5 }, 16, 8)).toBeNull();
    expect(detectFieldBounds({ width: 0, height: 0, data: [] }, 16, 8)).toBeNull();
  });

  it("rejects corrupt channel values instead of calibrating from the remaining pixels", () => {
    const p = outpostPicture();
    const data = Array.from(p.data);
    for (const value of [NaN, Infinity, -1, 256]) {
      data[0] = value;
      expect(detectFieldBounds({ ...p, data }, 16, 8)).toBeNull();
    }
  });

  it("matches the bundled 2026 calibration without including the outposts", () => {
    const p = bundledPixels();
    const result = detectFieldBounds(p, 16.541, 8.0693);
    expect(result?.method).toBe("walls");
    for (const edge of ["left", "top", "right", "bottom"] as const) {
      expect(Math.abs(result!.box[edge] - BUILTIN_FIELD_2026_CORNERS[edge])).toBeLessThanOrEqual(2);
    }
  });
});
