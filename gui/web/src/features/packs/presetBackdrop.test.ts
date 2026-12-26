import { describe, it, expect } from "vitest";
import { PRESETS } from "./presets";
import { existsSync, readFileSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { BUILTIN_CENTER_FIELDS_BY_YEAR, BUILTIN_FIELD_2026_CORNERS as C, BUILTIN_FIELDS_BY_YEAR } from "./images/fieldImages";
import { fieldCornersFromAlign } from "./images/fieldCalibration";
import { bundledFieldImage, defaultFieldImage, usePackStore } from "./packStore";
import { bundledFieldImagePath } from "../../test/paths";

// the bundled render carries a surround, so its own corners are not the
// field's corners. A backdrop that claims they are draws every shape about 3%
// out from the field beneath it, and leaves the renderer needing per-image
// constants.
describe("the bundled preset's backdrop", () => {
  const pack = PRESETS[0];

  it("declares where the field sits in its own image, rather than assuming the whole image", () => {
    const img = pack.fieldImage!;
    expect(img.align.p0[0]).not.toBe(0);
    const back = fieldCornersFromAlign(img.align, C.imgW, C.imgH, pack.fieldLen, pack.fieldWid);
    for (const k of ["left", "top", "right", "bottom"] as const) expect(back[k]).toBeCloseTo(C[k], 2);
  });

  it("places the surround outside the field, half a metre on every side", () => {
    const { p0, p1 } = pack.fieldImage!.align;
    expect(p0[0]).toBeCloseTo(-0.5, 2);
    expect(p0[1]).toBeCloseTo(-0.5, 2);
    expect(p1[0]).toBeCloseTo(pack.fieldLen + 0.5, 2);
    expect(p1[1]).toBeCloseTo(pack.fieldWid + 0.5, 2);
  });

  it("offers the same calibration when a new pack takes the bundled backdrop", () => {
    expect(defaultFieldImage(pack.fieldLen, pack.fieldWid).align).toEqual(pack.fieldImage!.align);
  });
});

describe.each([[2025, "REEFSCAPE 2025"], [2024, "CRESCENDO 2024"]] as const)("the %i default's backdrop", (year, name) => {
  const pack = PRESETS.find((preset) => preset.name === name)!;
  const field = BUILTIN_FIELDS_BY_YEAR[year];

  it("opens on its own season's render, with the field filling the image", () => {
    expect(pack.fieldImage!.dataUrl).toBe(field.src);
    expect(pack.fieldImage!.align).toEqual({ p0: [0, 0], p1: [pack.fieldLen, pack.fieldWid] });
  });

  it("is offered the same render when the pack is imported or re-picked", () => {
    expect(bundledFieldImage(pack, year)).toEqual(pack.fieldImage);
    const imported = usePackStore.getState().addPackToml(`[meta]\nname = "Imported"\nyear = ${year}\nversion = 1\n\n[field]\nlengthM = ${pack.fieldLen}\nwidthM = ${pack.fieldWid}\n`);
    expect(imported.fieldImage?.dataUrl).toBe(field.src);
  });

  it("leaves the backdrop empty for an imported pack that names its own image", () => {
    const imported = usePackStore.getState().addPackToml(`[meta]\nname = "Imported"\nyear = ${year}\nversion = 1\nfieldImage = "/fields/mine.png"\nfieldImageCorners = [1, 2, 3, 4]\n\n[field]\nlengthM = ${pack.fieldLen}\nwidthM = ${pack.fieldWid}\n`);
    expect(imported.fieldImage).toBeNull();
  });
});

describe.each([2026, 2025, 2024])("the %i field center default's backdrop", (year) => {
  const corner = PRESETS.find((preset) => preset.year === year && preset.origin !== "fieldCenter")!;
  const center = PRESETS.find((preset) => preset.year === year && preset.origin === "fieldCenter")!;

  it("is the turned render, its image corners a half turn from the corner pack's", () => {
    expect(center.fieldImage!.dataUrl).toBe(BUILTIN_CENTER_FIELDS_BY_YEAR[year].src);
    const { p0, p1 } = corner.fieldImage!.align, turned = center.fieldImage!.align;
    expect(turned.p0[0]).toBeCloseTo(corner.fieldLen / 2 - p1[0], 6);
    expect(turned.p0[1]).toBeCloseTo(corner.fieldWid / 2 - p1[1], 6);
    expect(turned.p1[0]).toBeCloseTo(corner.fieldLen / 2 - p0[0], 6);
    expect(turned.p1[1]).toBeCloseTo(corner.fieldWid / 2 - p0[1], 6);
  });

  it("is offered again when the pack is imported or re-picked", () => {
    expect(bundledFieldImage(center, year)).toEqual(center.fieldImage);
  });
});

describe("the bundled renders", () => {
  const publicDir = dirname(dirname(bundledFieldImagePath));

  it.each([...Object.values(BUILTIN_FIELDS_BY_YEAR), ...Object.values(BUILTIN_CENTER_FIELDS_BY_YEAR)])("$src has the pixel size of its calibration", ({ src, corners }) => {
    const png = readFileSync(resolve(publicDir, src.slice(1)));
    expect([png.readUInt32BE(16), png.readUInt32BE(20)]).toEqual([corners.imgW, corners.imgH]);
  });

  it("ship beside the license they are distributed under", () => {
    const notice = resolve(publicDir, "fields/LICENSE-PathPlanner.txt");
    expect(existsSync(notice)).toBe(true);
    expect(readFileSync(notice, "utf8")).toMatch(/MIT License[\s\S]*Copyright \(c\) 2022 Michael Jansen/);
  });
});
