import { describe, it, expect } from "vitest";
import { parseTagLayout, fieldSizeGap, tagOrigin, fieldImageRef, fieldImageCorners } from "./tagLayout";

// the real shape of WPILib's 2026-rebuilt-welded.json, trimmed to three tags.
const LAYOUT = {
  tags: [
    { ID: 25, pose: { translation: { x: 4.0219, y: 4.3902, z: 1.124 }, rotation: {} } },
    { ID: 19, pose: { translation: { x: 5.2292, y: 3.679, z: 1.124 }, rotation: {} } },
    { ID: 3, pose: { translation: { x: 11.3119, y: 4.3902, z: 1.124 }, rotation: {} } },
  ],
  field: { length: 16.541, width: 8.069 },
};

describe("tag layout", () => {
  it("reads surveyed poses and the field size the layout states", () => {
    const l = parseTagLayout(LAYOUT);
    expect(l.tags).toHaveLength(3);
    expect(l.tags[0]).toEqual({ id: 25, x: 4.0219, y: 4.3902 });
    expect(l.fieldLen).toBe(16.541);
  });

  it("measures the gap between the layout's field size and the pack's", () => {
    // the bundled pack says 8.0693 where the survey says 8.069: 0.3 mm.
    const gap = fieldSizeGap(parseTagLayout(LAYOUT), 16.541, 8.0693)!;
    expect(gap.len).toBeCloseTo(0, 3);
    expect(gap.wid).toBeCloseTo(0.3, 3);
  });

  it("tells a layout measured from the field center from one measured from the corner", () => {
    expect(tagOrigin(parseTagLayout(LAYOUT).tags)).toBe("alwaysBlue");
    // a tag on the wall can sit a little behind zero.
    expect(tagOrigin([{ x: -0.04, y: 7.4 }, { x: 16.5, y: 0.6 }])).toBe("alwaysBlue");
    expect(tagOrigin([{ x: 4.2486, y: -0.3557 }, { x: -3.0414, y: -0.3557 }])).toBe("fieldCenter");
  });

  it("rejects a file that is not a layout", () => {
    expect(() => parseTagLayout({ hello: 1 })).toThrow(/not a WPILib field or AprilTag layout/);
    expect(() => parseTagLayout({ tags: [{ ID: "x" }] })).toThrow(/no tags with poses/);
  });

  it("finds the optional meta links, and minds their absence", () => {
    const toml = `[meta]\nname = "X"\nfieldImage = "/fields/f.png"\nfieldImageCorners = [100, 100, 3408, 1714]\n`;
    expect(fieldImageRef(toml)).toBe("/fields/f.png");
    expect(fieldImageCorners(toml)).toEqual([100, 100, 3408, 1714]);
    const bare = `[meta]\nname = "X"\n`;
    expect(fieldImageRef(bare)).toBeNull();
    expect(fieldImageCorners(bare)).toBeNull();
  });
});

// WPILib's newer fields/ module puts the tags, the field size and the image
// calibration in one file, so attaching it calibrates a season's pack outright.
const UNIFIED = {
  name: "2026 FRC Rebuilt Welded",
  "field-image": { path: "2026-rebuilt.png", top: 121, left: 254, bottom: 1917, right: 3951 },
  "field-dimensions": { length: 16.541, width: 8.069 },
  "field-tags": [{ ID: 1, pose: { translation: { x: 11.8779798, y: 7.4247756, z: 0.889 } } }],
};

describe("the unified fields/ file", () => {
  it("reads its tags, its field size and its image corners", () => {
    const l = parseTagLayout(UNIFIED);
    expect(l.tags).toEqual([{ id: 1, x: 11.8779798, y: 7.4247756 }]);
    expect(l.fieldLen).toBe(16.541);
    expect(l.image).toEqual({ path: "2026-rebuilt.png", left: 254, top: 121, right: 3951, bottom: 1917 });
  });

  it("leaves image undefined for an AprilTag-only layout", () => {
    expect(parseTagLayout(LAYOUT).image).toBeUndefined();
  });
});

describe("the [meta] links as TOML writes them", () => {
  it("reads quoted keys, literal strings and a corner list over several lines", () => {
    const toml = `[meta]\n"name" = "X"\n'fieldImage' = '/fields/f.png' # backdrop\n"fieldImageCorners" = [\n  100, 100,\n  3408, 1714,\n]\n`;
    expect(fieldImageRef(toml)).toBe("/fields/f.png");
    expect(fieldImageCorners(toml)).toEqual([100, 100, 3408, 1714]);
  });

  it("reads them only from [meta]", () => {
    const toml = `[meta]\nname = "X"\n\n[[obstacles]]\nfieldImage = "/fields/f.png"\nfieldImageCorners = [1, 2, 3, 4]\n`;
    expect(fieldImageRef(toml)).toBeNull();
    expect(fieldImageCorners(toml)).toBeNull();
  });
});
